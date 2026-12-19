"""Simulated cart hardware the real firmwares talk to (the "plant" side of SIL).

Every model speaks the same wire protocol as the real part, so the firmware can't
tell it's in a sim:

  EpasEcu          DCE EPAS18 Ultra on the EPAS bus (Motion CAN2, 250k, 11-bit)
  KartechActuator  Kar-Tech 1A001HAJ on the brake bus (Pedals CAN3, 250k, 29-bit)
  GemVcu           GEM E4 vehicle controller broadcasting J1939 (Pedals CAN2, read-only)
  ThrottlePath     DPDT relay + MCP4725 DAC pair -> GEM throttle input (with the
                   controller's two-channel plausibility check)
  SafetyLoop       dash + passenger mushrooms + wireless E-stop RX in series ->
                   Kilovac LEV200 -> 12 V actuator rail; plus dash buttons,
                   brake-pedal switch, wheel touch sensor (Pedals GPIO)

Numbers marked MEASURED come from the cart / bench (see repo docs). Numbers
marked MODEL are engineering estimates — calibrate them against cart logs.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from . import dbw

# ---------------------------------------------------------------- pins (pedals_teensy/src/main.cpp)
PIN_RELAY_COIL, PIN_BTN_ARM, PIN_BTN_ENGAGE, PIN_BTN_DISENG = 2, 3, 4, 5
PIN_ESTOP_SENSE, PIN_BRAKE_PEDAL, PIN_WHEEL_TOUCH = 6, 7, 8
PIN_PEDAL_T1, PIN_PEDAL_T2 = 14, 15
BUS_DBW, BUS_EPAS, BUS_J1939, BUS_KARTECH = 1, 2, 2, 3   # FlexCAN index per firmware

STEERING_RATIO = 16.0          # gem_dbw_bridge / cart_parameters
MAX_ROAD_DEG = 28.0            # MEASURED-ish: cart_parameters.xacro max steer


@dataclass
class EpasEcu:
    """EPAS18 Ultra + column. Angle sensor bits grow to the RIGHT (LH stop < RH stop,
    DCE calibration rule). Torque demand + = RIGHT (dbw_can_protocol.h)."""
    center_bits: float = 128.0          # PLACEHOLDER — must match motion_teensy EPAS_ANGLE_CENTER_BITS
    deg_per_bit: float = 3.6            # PLACEHOLDER — must match EPAS_CENTIDEG_PER_BIT / 100
    deadband_bits: int = 4              # MEASURED (reference_epas18_ultra.md)
    rate_per_bit: float = 9.0           # MODEL: handwheel deg/s per torque bit past the deadband
    rate_max: float = 540.0             # MODEL: deg/s handwheel slew at full torque
    tau: float = 0.06                   # MODEL: motor/column lag (s)
    timeout_ms: int = 200               # MEASURED (DCE manual): no msg#3 -> local assist
    period_ms: int = 100                # MEASURED (DCE manual): msg#1 / msg#2 period
    hw_deg: float = 0.0                 # handwheel angle, + = RIGHT (sensor sense)
    rate: float = 0.0
    driver_torque_bits: float = 0.0     # scenario: driver grabbing the wheel
    map_sel: int = 0
    torque_cmd: int = 128
    last_cmd_ms: int = -10_000
    next_tx_ms: int = 0
    powered: bool = True
    frames_rx: int = 0

    @property
    def remote(self):
        return self.powered and self.map_sel in (1, 2, 3, 4, 5)

    def on_frame(self, now_ms, can_id, ext, data):
        if not self.powered or ext or can_id != dbw.C["ID_EPAS_MSG3"]:
            return
        self.map_sel, self.torque_cmd = data[0], data[1]
        self.last_cmd_ms = now_ms
        self.frames_rx += 1

    def step(self, now_ms, dt, speed):
        if now_ms - self.last_cmd_ms > self.timeout_ms:
            self.map_sel = 0
        target = 0.0
        if self.remote:
            t = self.torque_cmd - 128
            if abs(t) > self.deadband_bits:
                target = math.copysign(min(self.rate_max, (abs(t) - self.deadband_bits) * self.rate_per_bit), t)
            # dry-steer at standstill is slower (tyre scrub)
            target *= 0.6 + 0.4 * min(1.0, speed / 1.0)
        # driver torque drives the column too (assist in local mode, fights in remote)
        target += self.driver_torque_bits * self.rate_per_bit * (2.0 if not self.remote else 1.0)
        self.rate += (target - self.rate) * min(1.0, dt / self.tau)
        lim = MAX_ROAD_DEG * STEERING_RATIO
        self.hw_deg = float(np.clip(self.hw_deg + self.rate * dt, -lim, lim))
        if abs(self.hw_deg) >= lim:
            self.rate = 0.0

    @property
    def road_angle_left_rad(self):
        return -math.radians(self.hw_deg / STEERING_RATIO)

    def angle_bits(self):
        return int(np.clip(round(self.center_bits + self.hw_deg / self.deg_per_bit), 0, 255))

    def tx(self, now_ms):
        """msg#1 (0x290) and msg#2 (0x292) every period_ms while powered."""
        if not self.powered or now_ms < self.next_tx_ms:
            return []
        self.next_tx_ms = now_ms + self.period_ms
        drv = int(np.clip(round(self.driver_torque_bits), -60, 60))
        noise = int(np.random.randint(-1, 2))
        duty = min(100, abs(self.torque_cmd - 128) * 100 // 64) if self.remote else 0
        m1 = bytes([abs(drv) & 0xFF, duty, duty // 3, 138, 0, 30,
                    (128 + drv + noise) & 0xFF, (128 - drv - noise) & 0xFF])
        lim = MAX_ROAD_DEG * STEERING_RATIO
        limit_flags = (0x01 if self.hw_deg <= -lim + 1 else 0) | (0x02 if self.hw_deg >= lim - 1 else 0)
        if self.remote:
            limit_flags |= 0x80
        status = 0x08 if self.remote else 0
        m2 = bytes([self.angle_bits(), 0, 0, self.map_sel, 0, 0, status, limit_flags])
        return [(dbw.C["ID_EPAS_MSG1"], False, m1), (dbw.C["ID_EPAS_MSG2"], False, m2)]


@dataclass
class KartechActuator:
    """1A001HAJ per datasheet rev 1.30 + bench findings (cmd 0x00FF0000, report 0x00FF0001)."""
    cmd_id: int = 0x00FF0000            # MEASURED on the bench 2026-07-17
    report_id: int = 0x00FF0001
    pos_release: int = 600              # PLACEHOLDER — must match kartech_brake.h POS_RELEASE
    pos_full: int = 2500                # PLACEHOLDER — must match kartech_brake.h POS_FULL
    speed_counts_s: float = 2000.0      # MODEL: ~2 in/s loaded stroke speed
    failsafe_ms: int = 1000             # MEASURED (datasheet)
    pos: float = 600.0
    target: int = 600
    clutch: bool = False
    motor: bool = False
    last_cmd_ms: int = -10_000
    clutch_on_ms: int = 0
    powered: bool = True
    ignored_frames: int = 0             # frames on a wrong ID / bad format (diagnostic)
    sequencing_violations: int = 0
    auto_reply: bool = False

    def on_frame(self, now_ms, can_id, ext, data):
        if not self.powered:
            return
        if not ext or can_id != self.cmd_id or data[0] != 0x0F:
            self.ignored_frames += 1
            return
        counts = data[2] | ((data[3] & 0x1F) << 8)
        clutch, motor = bool(data[3] & 0x80), bool(data[3] & 0x40)
        if clutch and not self.clutch:
            self.clutch_on_ms = now_ms
        if motor and not self.motor and now_ms - self.clutch_on_ms < 20 and not self.clutch:
            self.sequencing_violations += 1
        self.clutch, self.motor = clutch, motor
        if 550 <= counts <= 3450:
            self.target = counts
        else:
            self.ignored_frames += 1
        self.auto_reply = bool(data[1] & 0x40)
        self.last_cmd_ms = now_ms

    def step(self, now_ms, dt):
        if not self.powered or now_ms - self.last_cmd_ms > self.failsafe_ms:
            self.clutch = self.motor = False
        if self.clutch and self.motor:
            d = self.target - self.pos
            self.pos += float(np.clip(d, -self.speed_counts_s * dt, self.speed_counts_s * dt))
        elif not self.clutch:
            # shaft free: the brake pedal's return spring pushes the rod back
            self.pos += float(np.clip(self.pos_release - self.pos, -3000 * dt, 3000 * dt))

    @property
    def brake_frac(self):
        """Fraction of full service braking the pedal sees (linear in rod travel)."""
        return float(np.clip((self.pos - self.pos_release) / (self.pos_full - self.pos_release), 0, 1))

    def tx(self, now_ms, tick):
        if not self.powered or not self.auto_reply or tick % 4:
            return []
        p = int(self.pos)
        return [(self.report_id, True, bytes([152, 0, p & 0xFF, (p >> 8) & 0xFF, 0, 0, 0,
                                             (0x80 if self.clutch else 0) | (0x40 if self.motor else 0)]))]


@dataclass
class ThrottlePath:
    """MCP4725 pair through the DPDT relay into the GEM controller's two throttle inputs."""
    vref: float = 5.0                   # pedals_teensy DAC_VREF_V
    v1_rest: float = 0.573              # MEASURED 2026-07-30 pedal sweep
    v1_full: float = 1.54
    v2_rest: float = 1.087
    v2_full: float = 3.10
    plaus_tol_v: float = 0.30           # MODEL: controller's channel-agreement window
    plaus_ms: int = 100
    v_top: float = 11.2                 # 25 mph GEM top speed at full pedal
    k_speed: float = 1.5                # MODEL: speed-loop gain of the traction controller
    a_max: float = 1.8                  # MODEL: m/s^2 launch accel cap
    disagree_ms: int = 0
    faulted: bool = False

    def pedal(self, relay_on, dac1, dac2, driver_pedal=0.0, dt_ms=5):
        """Returns (pedal fraction seen by the controller, v1, v2)."""
        if relay_on:
            v1, v2 = dac1 / 4095 * self.vref, dac2 / 4095 * self.vref
        else:
            v1 = self.v1_rest + driver_pedal * (self.v1_full - self.v1_rest)
            v2 = self.v2_rest + driver_pedal * (self.v2_full - self.v2_rest)
        expect_v2 = 2.074 * v1 - 0.094            # MEASURED channel relation
        if abs(v2 - expect_v2) > self.plaus_tol_v:
            self.disagree_ms += dt_ms
            if self.disagree_ms >= self.plaus_ms:
                self.faulted = True               # latched until key-off, like the real controller
        else:
            self.disagree_ms = 0
        if self.faulted:
            return 0.0, v1, v2
        return float(np.clip((v1 - self.v1_rest) / (self.v1_full - self.v1_rest), 0, 1)), v1, v2

    def drive_accel(self, pedal, v):
        if pedal <= 0.01:
            return 0.0
        return float(np.clip(self.k_speed * (pedal * self.v_top - v), 0.0, self.a_max))


@dataclass
class GemVcu:
    """J1939 broadcasts the Pedals Teensy sniffs (decoded per the 2020 PGN dictionary)."""
    sa: int = 0x03
    gear: int = 70                      # 'F'
    pack_v: int = 51                    # pack voltage TBD (48 vs 72 V) — CLAUDE.md
    next_ms: int = 0

    def tx(self, now_ms, speed_mps):
        if now_ms < self.next_ms:
            return []
        self.next_ms = now_ms + 100
        mph = int(abs(speed_mps) * 2.23694)           # byte 4 = whole mph (2020 dictionary)
        ccvs = bytes([0, 0, 0, mph & 0xFF, 0, 0, 0, 0])
        etc2 = bytes([0, 0, 0, 0, 0, self.gear, 0, 0])
        eec1 = bytes([0, 0, 0, self.pack_v, 0, 0, 0, 0])
        return [((6 << 26) | (0xFEF1 << 8) | self.sa, True, ccvs),
                ((6 << 26) | (0xF005 << 8) | self.sa, True, etc2),
                ((3 << 26) | (0xF004 << 8) | self.sa, True, eec1)]


@dataclass
class SafetyLoop:
    """Hardware kill chain (WIRING_DIAGRAM.md §4): all NC contacts in series -> Kilovac coil."""
    dash_mushroom: bool = True          # True = closed (not pressed)
    passenger_mushroom: bool = True
    wireless_rx: bool = True            # Telecrane F24-8D safety contact
    contactor_delay_ms: int = 25        # MODEL: LEV200 dropout time
    open_since_ms: int = -1

    @property
    def loop_closed(self):
        return self.dash_mushroom and self.passenger_mushroom and self.wireless_rx

    def rail_on(self, now_ms):
        if self.loop_closed:
            self.open_since_ms = -1
            return True
        if self.open_since_ms < 0:
            self.open_since_ms = now_ms
        return now_ms - self.open_since_ms < self.contactor_delay_ms


@dataclass
class DashPanel:
    """Momentary dash buttons (active LOW) — pressed for 120 ms when tapped."""
    held: dict = field(default_factory=dict)   # pin -> release time ms

    def tap(self, pin, now_ms):
        self.held[pin] = now_ms + 120

    def level(self, pin, now_ms):
        return 0 if self.held.get(pin, -1) > now_ms else 1
