"""GNSS wire formats for the dual u-blox ZED-F9P setup: geodesy, NMEA + UBX writers
and parsers, and a byte-stream splitter. The sim's receiver model (gemsys/gnss.py)
emits these formats and the cart's serial ports deliver them, so the same EKF code
consumes both.

Rover F9P (front antenna)  -> NMEA GGA + RMC + GST at 10 Hz (position, fix type,
                              speed/course, per-axis 1-sigma accuracy)
Moving-base pair           -> UBX-NAV-RELPOSNED (0x01 0x3C) at 10 Hz: heading of
                              the rear->front antenna baseline and its accuracy
IMU (BNO086 / VN-100)      -> yaw rate at 100 Hz with bias + noise

Antennas (Hardware/cart_parameters.md): ant1 (front) x=+0.60, ant2 (rear) x=-0.40,
z=2.05 from base_link (vehicle centre) -> 1.00 m baseline.

Sim frame convention: world x = East, y = North, yaw CCW from East. Geodetic
conversion is local-tangent-plane about DATUM (error < 1 mm over a campus).

Error model per fix type (MODEL values from u-blox F9P spec sheet + typical
urban/canopy behaviour — calibrate against a logged FAU drive):
  RTK fixed  q=4   ~1.5 cm             needs NTRIP corrections + good sky
  RTK float  q=5   ~20-40 cm + drifting bias
  DGNSS/SBAS q=2   ~0.6 m + bias
  single     q=1   ~1.2 m + slowly drifting bias (1-3 m)
  no fix     q=0
"""
import math
import struct
from dataclasses import dataclass

import numpy as np

# FAU Boca Raton main campus (approx., near the Breezeway). Override per mission.
DATUM = (26.37250, -80.10200, 3.0)
A_WGS84, E2_WGS84 = 6378137.0, 6.69437999014e-3
ANT1_X, ANT2_X, ANT_Z = 0.60, -0.40, 2.05


# ---------------------------------------------------------------- geodesy
def _radii(lat):
    s = math.sin(math.radians(lat))
    rn = A_WGS84 / math.sqrt(1 - E2_WGS84 * s * s)
    rm = rn * (1 - E2_WGS84) / (1 - E2_WGS84 * s * s)
    return rm, rn


def enu_to_geodetic(e, n, u=0.0, datum=DATUM):
    lat0, lon0, h0 = datum
    rm, rn = _radii(lat0)
    return (lat0 + math.degrees(n / (rm + h0)),
            lon0 + math.degrees(e / ((rn + h0) * math.cos(math.radians(lat0)))), h0 + u)


def geodetic_to_enu(lat, lon, h=None, datum=DATUM):
    lat0, lon0, h0 = datum
    rm, rn = _radii(lat0)
    return (math.radians(lon - lon0) * (rn + h0) * math.cos(math.radians(lat0)),
            math.radians(lat - lat0) * (rm + h0), (h if h is not None else h0) - h0)


# ---------------------------------------------------------------- NMEA
def _nmea(body):
    ck = 0
    for ch in body:
        ck ^= ord(ch)
    return f"${body}*{ck:02X}"


def _dm(deg, is_lat):
    hemi = ("N" if deg >= 0 else "S") if is_lat else ("E" if deg >= 0 else "W")
    deg = abs(deg)
    d = int(deg)
    m = (deg - d) * 60
    return (f"{d:02d}{m:010.7f}" if is_lat else f"{d:03d}{m:010.7f}"), hemi


def _hms(t):
    t = t % 86400
    return f"{int(t // 3600):02d}{int(t % 3600 // 60):02d}{t % 60:05.2f}"


def nmea_gga(t, lat, lon, alt, q, nsat, hdop, age=None):
    la, ns = _dm(lat, True)
    lo, ew = _dm(lon, False)
    age_s = f"{age:.1f}" if (age is not None and q in (2, 4, 5)) else ""
    return _nmea(f"GNGGA,{_hms(t)},{la},{ns},{lo},{ew},{q},{nsat:02d},{hdop:.2f},{alt:.3f},M,-28.000,M,{age_s},0000")


def nmea_rmc(t, lat, lon, sog_mps, cog_deg, valid):
    la, ns = _dm(lat, True)
    lo, ew = _dm(lon, False)
    return _nmea(f"GNRMC,{_hms(t)},{'A' if valid else 'V'},{la},{ns},{lo},{ew},"
                 f"{sog_mps * 1.943844:.3f},{cog_deg % 360:.2f},171226,,,{'R' if valid else 'N'},V")


def nmea_gst(t, sig_lat, sig_lon, sig_alt):
    return _nmea(f"GNGST,{_hms(t)},0.0,,,,{sig_lat:.3f},{sig_lon:.3f},{sig_alt:.3f}")


def parse_nmea(line):
    """Returns (type, dict) or (None, None) on a bad checksum / unknown sentence."""
    if not line.startswith("$") or "*" not in line:
        return None, None
    body, ck = line[1:].split("*", 1)
    c = 0
    for ch in body:
        c ^= ord(ch)
    if f"{c:02X}" != ck.strip()[:2].upper():
        return None, None
    f = body.split(",")
    typ = f[0][2:]

    def deg(v, h, is_lat):
        if not v:
            return None
        dd = 2 if is_lat else 3
        x = int(v[:dd]) + float(v[dd:]) / 60
        return -x if h in "SW" else x

    if typ == "GGA":
        tod = (int(f[1][:2]) * 3600 + int(f[1][2:4]) * 60 + float(f[1][4:])) if f[1] else None
        return "GGA", dict(tod=tod, lat=deg(f[2], f[3], True), lon=deg(f[4], f[5], False), q=int(f[6] or 0),
                           nsat=int(f[7] or 0), hdop=float(f[8] or 99), alt=float(f[9] or 0),
                           age=float(f[13]) if f[13] else None)
    if typ == "RMC":
        return "RMC", dict(valid=f[2] == "A", sog=float(f[7] or 0) / 1.943844, cog=float(f[8] or 0))
    if typ == "GST":
        return "GST", dict(sig_lat=float(f[6] or 99), sig_lon=float(f[7] or 99), sig_alt=float(f[8] or 99))
    return None, None


# ---------------------------------------------------------------- UBX-NAV-RELPOSNED
def _ubx(cls, mid, payload):
    msg = bytes([cls, mid]) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for x in msg:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + msg + bytes([a, b])


def ubx_relposned(itow_ms, n, e, d, heading_deg, acc_heading_deg, carr, heading_valid):
    length = math.sqrt(n * n + e * e + d * d)
    flags = 0x1 | 0x2 | 0x4 | (carr << 3) | 0x20 | (0x100 if heading_valid else 0)
    payload = struct.pack("<BBHIiiiiiI bbbb IIIII I", 1, 0, 0, itow_ms,
                          int(n * 100), int(e * 100), int(d * 100), int(length * 100),
                          int(heading_deg * 1e5), 0, 0, 0, 0, 0,
                          100, 100, 100, 100, int(acc_heading_deg * 1e5), 0)
    payload += struct.pack("<I", flags)
    assert len(payload) == 64
    return _ubx(0x01, 0x3C, payload)


def parse_ubx(frame):
    if len(frame) < 8 or frame[:2] != b"\xb5\x62":
        return None, None
    cls, mid, ln = frame[2], frame[3], struct.unpack("<H", frame[4:6])[0]
    msg = frame[2:6 + ln]
    a = b = 0
    for x in msg:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    if frame[6 + ln:8 + ln] != bytes([a, b]):
        return None, None
    p = frame[6:6 + ln]
    if (cls, mid) == (0x01, 0x3C) and ln == 64:
        flags = struct.unpack("<I", p[60:64])[0]
        return "RELPOSNED", dict(
            itow=struct.unpack("<I", p[4:8])[0],
            length_m=struct.unpack("<i", p[20:24])[0] / 100,
            heading_deg=struct.unpack("<i", p[24:28])[0] * 1e-5,
            acc_heading_deg=struct.unpack("<I", p[52:56])[0] * 1e-5,
            carr=(flags >> 3) & 3, heading_valid=bool(flags & 0x100), rel_valid=bool(flags & 0x4))
    return None, None




# ---------------------------------------------------------------- serial stream
class GnssStream:
    """Split a raw receiver byte stream into ("nmea", str) and ("ubx", bytes) messages.
    A u-blox port interleaves both; garbage between messages is skipped."""
    MAX_UBX = 1024

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            b = self.buf
            i_n, i_u = b.find(b"$"), b.find(b"\xb5\x62")
            starts = [i for i in (i_n, i_u) if i >= 0]
            if not starts:
                del b[:max(0, len(b) - 1)]          # keep a possible half sync byte
                return out
            i = min(starts)
            del b[:i]
            if b[:1] == b"$":
                j = b.find(b"\n")
                if j < 0:
                    if len(b) > 200:
                        del b[:1]
                    return out
                line = bytes(b[:j]).decode("ascii", "replace").strip()
                del b[:j + 1]
                out.append(("nmea", line))
            else:
                if len(b) < 6:
                    return out
                ln = b[4] | (b[5] << 8)
                if ln > self.MAX_UBX:
                    del b[:2]
                    continue
                if len(b) < 8 + ln:
                    return out
                out.append(("ubx", bytes(b[:8 + ln])))
                del b[:8 + ln]
