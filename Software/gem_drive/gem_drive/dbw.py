"""Jetson side of the drive-by-wire bus: heartbeat + operator request byte, the three
command frames, and the longitudinal (speed) controller.

The SAME class runs in the sim (against the real firmware compiled for the host, SIL)
and on the cart (against SocketCAN can0). It only needs a `hw` object with:

    hw.now_ms                 monotonic milliseconds (int)
    hw.jetson_send(id, data)  put one 8-byte standard-ID frame on the DBW bus
    hw.jetson_recv()          -> iterable of (id, data) received since the last call

On the cart that is io_can.SocketCanBus. In the sim it is gemsys.hardware.CartHardware.

  - JETSON_HEARTBEAT 0x100 every PERIOD_HEARTBEAT_MS, CRC-16 filled in. Its `state`
    byte carries the operator's REQUEST (pedals_teensy main.cpp): FAULT = soft E-stop,
    ACTIVE edge = engage (from ARMED only), ACTIVE->DISENGAGED edge = disengage.
  - STEER/THROTTLE/BRAKE commands every PERIOD_CMD_MS while a fresh command is set;
    stale (> WATCHDOG_TIMEOUT_MS) -> stop sending, the Teensies time out and go safe.
  - Speed controller: feed-forward from the GEM traction-controller model + PI on the
    fused speed -> throttle permil or brake permil. The Pedals firmware still caps
    throttle at 250 permil (5 mph governor) whatever this sends.
"""
import math

import numpy as np

from . import protocol as dbw

STEERING_RATIO = 16.0            # handwheel : road wheel (EPAS18 install, cart_parameters.md)
MAX_ROAD_WHEEL = math.radians(28.0)
GOVERNOR_PERMIL = 250
STEER_SLEW_DECIDEG_S = 5400      # 540 deg/s handwheel = 34 deg/s road wheel

# GEM traction controller, as modelled from the 2026-07-30 pedal sweep (gemsys/plant.py):
# accel = k_speed * (pedal * v_top - v). CALIBRATE on the cart (README: speed-loop check).
GEM_V_TOP = 11.2                 # m/s at full pedal (25 mph)
GEM_K_SPEED = 1.5                # 1/s


class JetsonDBW:
    def __init__(self, hw, max_brake_decel=3.0, v_top=GEM_V_TOP, k_speed=GEM_K_SPEED):
        self.hw = hw
        self.alive = True                 # sim fault injection: Jetson process crash
        self.request = dbw.DISENGAGED
        self.hb_counter = 0
        self.next_hb_ms = 0
        self.next_cmd_ms = 0
        self.cmd = None                   # (road_angle_rad, v_ref, a_ff) or None = no command
        self.cmd_time_ms = -1
        self.i_err = 0.0
        self.v_top, self.k_speed = v_top, k_speed
        self.max_brake_decel = max_brake_decel
        self.state = {}                   # latest decoded frame of each kind
        self.rx_ms = {}                   # when each kind was last received
        self.out = dict(throttle=0, brake=0, steer_cd=0)

    def set_command(self, road_angle_rad, v_ref, a_ff=0.0):
        self.cmd = (road_angle_rad, v_ref, a_ff)
        self.cmd_time_ms = self.hw.now_ms

    def clear_command(self):
        self.cmd = None
        self.out = dict(throttle=0, brake=0, steer_cd=0)   # nothing is being sent

    # ---------------------------------------------------------------- decoded state
    def master_state(self):
        e = self.state.get("estop_state")
        return e["master_state"] if e else None

    def speed_mps(self):
        vs = self.state.get("vehicle_state")
        return vs["speed_mph_x100"] / 100 * 0.44704 if vs else None

    def steer_meas(self):
        """Measured road-wheel angle (rad, + left) from STEER_STATUS, or None."""
        ss = self.state.get("steer_status")
        return math.radians(ss["angle_decideg"] / 10.0) / STEERING_RATIO if ss else None

    # ---------------------------------------------------------------- control
    def _speed_ctrl(self, v_ref, v, a_ff, dt):
        err = v_ref - v
        if abs(err) < 0.5:                       # conditional integration (anti-windup)
            self.i_err = float(np.clip(self.i_err + err * dt, -1.0, 1.0))
        else:
            self.i_err *= 0.95
        a = a_ff + 0.9 * err + 0.4 * self.i_err
        if v_ref < 0.05 and v < 0.4:
            return 0, 450                       # hold at standstill
        if a >= -0.15:
            # inverse of the traction model: pedal that yields accel `a` at speed v
            pedal = (v + max(a, 0.0) / self.k_speed) / self.v_top
            return int(np.clip(pedal * 1000, 0, GOVERNOR_PERMIL)), 0
        self.i_err *= 0.98
        return 0, int(np.clip(-a / self.max_brake_decel * 1000, 0, 1000))

    def step(self, v_est):
        """Call often (>= 100 Hz). v_est = fused speed (m/s)."""
        hw, now = self.hw, self.hw.now_ms
        for cid, data in hw.jetson_recv():
            kind, d = dbw.decode(cid, data)
            if kind:
                key = kind if kind != "mcu_heartbeat" else f"hb_{cid:x}"
                self.state[key] = d
                self.rx_ms[key] = now
        if not self.alive:
            return
        if now >= self.next_hb_ms:
            self.next_hb_ms = now + dbw.C["PERIOD_HEARTBEAT_MS"]
            self.hb_counter = (self.hb_counter + 1) & 0xFFFFFFFF
            body = dbw.pack("jetson_heartbeat", counter=self.hb_counter, state=self.request)[:6]
            hw.jetson_send(dbw.C["ID_JETSON_HEARTBEAT"], body + dbw.crc16_ccitt(body).to_bytes(2, "little"))
        if now >= self.next_cmd_ms:
            self.next_cmd_ms = now + dbw.C["PERIOD_CMD_MS"]
            if self.cmd is None or now - self.cmd_time_ms > dbw.C["WATCHDOG_TIMEOUT_MS"]:
                return                          # stale -> stop sending; firmware goes safe
            road, v_ref, a_ff = self.cmd
            road = float(np.clip(road, -MAX_ROAD_WHEEL, MAX_ROAD_WHEEL))
            cd = int(round(math.degrees(road * STEERING_RATIO) * 10))     # handwheel decideg
            thr, brk = self._speed_ctrl(v_ref, v_est, a_ff, dbw.C["PERIOD_CMD_MS"] / 1000)
            self.out = dict(throttle=thr, brake=brk, steer_cd=cd)
            hw.jetson_send(dbw.C["ID_STEER_CMD"], dbw.pack("steer_cmd", angle_decideg=cd,
                                                           max_rate_decideg_s=STEER_SLEW_DECIDEG_S, enable=1))
            hw.jetson_send(dbw.C["ID_THROTTLE_CMD"], dbw.pack("throttle_cmd", throttle_permil=thr, enable=1))
            hw.jetson_send(dbw.C["ID_BRAKE_CMD"], dbw.pack("brake_cmd", brake_permil=brk, enable=1))
