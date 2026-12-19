"""Real-hardware I/O for the cart runtime. Each class is small and replaceable by a
test double with the same methods (see Sim/sidewalk_sim/gemsys/test_cart_runtime.py).

  SocketCanBus   DBW bus on can0 (500 kbps) — the `hw` interface JetsonDBW talks to
  Camera         USB camera (V4L2) or a video file, newest frame on a background thread
  SerialGnss     u-blox ZED-F9P ports (NMEA + UBX), optional NTRIP corrections -> rover
"""
import base64
import socket
import threading
import time
from collections import deque

import cv2

from .gnss import GnssStream


def now_ms():
    return int(time.monotonic() * 1000)


# ------------------------------------------------------------------------ CAN
class SocketCanBus:
    """python-can bus (SocketCAN on the Jetson; slcan/gs_usb for a CANable on a laptop),
    exposing the JetsonDBW `hw` interface."""

    def __init__(self, channel="can0", listen_only=False, interface="socketcan"):
        import can
        self.can = can
        kw = dict(receive_own_messages=False) if interface == "socketcan" else {}
        self.bus = can.interface.Bus(channel=channel, interface=interface, bitrate=500000, **kw)
        self.listen_only = listen_only
        self.rx = deque(maxlen=4096)
        self.tx_errors = 0
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._rx_loop, daemon=True)
        self._th.start()

    @property
    def now_ms(self):
        return now_ms()

    def _rx_loop(self):
        while not self._stop.is_set():
            m = self.bus.recv(timeout=0.2)
            if m is not None and not m.is_extended_id and not m.is_error_frame:
                self.rx.append((m.arbitration_id, bytes(m.data)))

    def jetson_send(self, can_id, data):
        if self.listen_only:
            return
        try:
            self.bus.send(self.can.Message(arbitration_id=can_id, data=data, is_extended_id=False), timeout=0.005)
        except self.can.CanError:
            self.tx_errors += 1

    def jetson_recv(self):
        out = []
        while self.rx:
            out.append(self.rx.popleft())
        return out

    def other_heartbeat_present(self, hb_id=0x100, listen_s=0.4):
        """Another Jetson process (e.g. the ROS gem_dbw_bridge) already owns the bus?"""
        t_end = time.monotonic() + listen_s
        while time.monotonic() < t_end:
            for cid, _ in self.jetson_recv():
                if cid == hb_id:
                    return True
            time.sleep(0.02)
        return False

    def close(self):
        self._stop.set()
        self._th.join(timeout=1)
        self.bus.shutdown()


# ------------------------------------------------------------------------ camera
class Camera:
    """Newest-frame grabber. src: '/dev/video0' / int index (V4L2) or a video file path.
    A file plays back in real time (frames are skipped if the consumer is slow)."""

    def __init__(self, src, width=1920, height=1080, fps=30, fourcc="MJPG"):
        self.src = src
        self.is_file = isinstance(src, str) and not src.startswith("/dev/video")
        if self.is_file:
            self.cap = cv2.VideoCapture(src)
            self.file_fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        else:
            dev = int(src.replace("/dev/video", "")) if isinstance(src, str) else int(src)
            self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
            self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {src}")
        self.frame, self.t, self.n, self.eof = None, 0.0, 0, False
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._th = threading.Thread(target=self._loop, daemon=True)
        self._th.start()

    def _loop(self):
        t0 = time.monotonic()
        while not self._stop.is_set():
            ok, f = self.cap.read()
            if not ok:
                if self.is_file:
                    self.eof = True
                    return
                time.sleep(0.01)
                continue
            if self.is_file:                     # pace to the file's frame rate
                due = t0 + self.n / self.file_fps
                d = due - time.monotonic()
                if d > 0:
                    time.sleep(d)
            with self._lock:
                self.frame, self.t = f, time.monotonic()
                self.n += 1

    def latest(self):
        """(frame BGR, capture time monotonic s, frame count) — frame None until the first."""
        with self._lock:
            return self.frame, self.t, self.n

    def age(self):
        """Seconds since the newest frame arrived (inf before the first)."""
        with self._lock:
            return time.monotonic() - self.t if self.frame is not None else float("inf")

    @property
    def size(self):
        return int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    def close(self):
        self._stop.set()
        self._th.join(timeout=1)
        self.cap.release()


# ------------------------------------------------------------------------ GNSS
class SerialGnss:
    """Reads the rover port (NMEA GGA/RMC/GST, 10 Hz) and the heading port
    (UBX-NAV-RELPOSNED, 10 Hz). They may be the same port. With `ntrip`, RTCM3
    corrections from the caster are written into the rover port (RTK needs them).

    ntrip: dict(host, port, mountpoint, user, password). Florida's FPRN network
    (free with registration) or a campus base station both work.
    """

    def __init__(self, rover="/dev/ttyACM0", heading=None, baud=460800, ntrip=None):
        import serial
        self.ports = {"rover": serial.Serial(rover, baud, timeout=0.05)}
        if heading and heading != rover:
            self.ports["heading"] = serial.Serial(heading, baud, timeout=0.05)
        self.q = deque(maxlen=2000)
        self.last_gga = None
        self.ntrip_state = "off" if not ntrip else "connecting"
        self._stop = threading.Event()
        self._ths = [threading.Thread(target=self._read, args=(p,), daemon=True) for p in self.ports.values()]
        if ntrip:
            self._ths.append(threading.Thread(target=self._ntrip, args=(ntrip,), daemon=True))
        for th in self._ths:
            th.start()

    def _read(self, port):
        st = GnssStream()
        while not self._stop.is_set():
            data = port.read(4096)
            if not data:
                continue
            t = time.monotonic()
            for kind, payload in st.feed(data):
                if kind == "nmea" and payload[3:6] == "GGA":
                    self.last_gga = payload
                self.q.append((t, kind, payload))

    def _ntrip(self, cfg):
        rover = self.ports["rover"]
        while not self._stop.is_set():
            try:
                s = socket.create_connection((cfg["host"], int(cfg.get("port", 2101))), timeout=10)
                auth = base64.b64encode(f"{cfg.get('user', '')}:{cfg.get('password', '')}".encode()).decode()
                s.sendall((f"GET /{cfg['mountpoint']} HTTP/1.0\r\nUser-Agent: NTRIP gem_drive/1.0\r\n"
                           f"Authorization: Basic {auth}\r\n\r\n").encode())
                hdr = s.recv(1024)
                if b"200" not in hdr.split(b"\r\n", 1)[0]:
                    self.ntrip_state = f"refused: {hdr[:40]!r}"
                    s.close()
                    time.sleep(10)
                    continue
                self.ntrip_state = "streaming"
                s.settimeout(5)
                last_gga_sent = 0.0
                while not self._stop.is_set():
                    if self.last_gga and time.monotonic() - last_gga_sent > 10:   # VRS mountpoints need it
                        s.sendall((self.last_gga + "\r\n").encode())
                        last_gga_sent = time.monotonic()
                    data = s.recv(4096)
                    if not data:
                        raise ConnectionError("caster closed")
                    rover.write(data)
            except (OSError, ConnectionError) as e:
                self.ntrip_state = f"reconnecting ({e.__class__.__name__})"
                time.sleep(3)

    def poll(self):
        """-> list of (t_monotonic, 'nmea'|'ubx', payload) since the last call."""
        out = []
        while self.q:
            out.append(self.q.popleft())
        return out

    def close(self):
        self._stop.set()
        for p in self.ports.values():
            p.close()
