"""The cart's electrical system in software: two real firmware images + plant models,
wired exactly as Hardware/WIRING_DIAGRAM.md (three isolated CAN buses, Pedals GPIO,
Kilovac-switched 12 V actuator rail).

    Jetson (python) ──┐
    Motion Teensy ────┼── DBW bus 500k (CAN1 on both Teensies)
    Pedals Teensy ────┘
    Motion CAN2  ── EPAS bus 250k ── EpasEcu
    Pedals CAN2  ── GEM J1939 250k (read-only; any TX here is flagged) ── GemVcu
    Pedals CAN3  ── Kar-Tech bus 250k ── KartechActuator
    Pedals GPIO  ── relay coil, dash buttons, E-stop sense, brake switch, wheel touch
    Pedals I2C   ── MCP4725 x2 -> relay -> GEM throttle inputs

`CartHardware.step(dt_ms)` advances everything by dt_ms (default 5 ms) and
returns the physical outputs the vehicle dynamics need.
"""
from collections import deque

import numpy as np

from . import dbw
from .plant import (BUS_DBW, BUS_EPAS, BUS_J1939, BUS_KARTECH, PIN_BRAKE_PEDAL, PIN_BTN_ARM,
                    PIN_BTN_DISENG, PIN_BTN_ENGAGE, PIN_ESTOP_SENSE, PIN_PEDAL_T1, PIN_PEDAL_T2,
                    PIN_RELAY_COIL, PIN_WHEEL_TOUCH, DashPanel, EpasEcu, GemVcu, KartechActuator,
                    SafetyLoop, ThrottlePath)
from .teensy_sil import Teensy


class CartHardware:
    def __init__(self, log_dir=None, fail_engage_brake=False):
        self.motion = Teensy("motion", log_dir and f"{log_dir}/motion_console.log")
        self.pedals = Teensy("pedals", log_dir and f"{log_dir}/pedals_console.log")
        self.epas = EpasEcu()
        self.kartech = KartechActuator()
        self.throttle = ThrottlePath()
        self.vcu = GemVcu()
        self.loop = SafetyLoop()
        self.dash = DashPanel()
        self.fail_engage_brake = fail_engage_brake   # Phase-4 spring/solenoid parking brake
        self.now_ms = 0
        self.tick = 0
        self.jetson_rx = deque(maxlen=4096)          # DBW frames for the Jetson
        self.motion_alive = True                     # fault injection: hang the Motion MCU
        self.pedals_alive = True
        self.driver_pedal = 0.0                      # safety driver's throttle foot
        self.foot_brake = 0.0                        # safety driver's brake foot 0..1
        self.wheel_touch = False
        self.j1939_tx_violations = 0
        self.dbw_log = deque(maxlen=200)             # recent decoded DBW traffic
        self.last = {}                               # latest decoded frame per kind (for HUD)
        self.relay_on = False
        self.rail_on = True
        self.parking_brake = 0.0
        self._boot()

    def _pedal_pins(self):
        return {PIN_ESTOP_SENSE: int(self.loop.loop_closed), PIN_BTN_ARM: 1, PIN_BTN_ENGAGE: 1,
                PIN_BTN_DISENG: 1, PIN_BRAKE_PEDAL: int(self.foot_brake > 0.05),
                PIN_WHEEL_TOUCH: 0 if self.wheel_touch else 1}

    def _boot(self):
        self.motion.boot()
        self.pedals.boot(self._pedal_pins())

    def key_cycle(self):
        """Turn the key off and on: both MCUs power-cycle (clears sticky FAULT)."""
        self.motion.power_cycle()
        self.pedals.power_cycle()
        self.throttle.faulted = False
        self._boot()

    # human actions the operator's buttons stand for (gem_drive.supervisor)
    def wireless_estop(self, open_):
        self.loop.wireless_rx = not open_

    def press_arm(self):
        self.dash.tap(PIN_BTN_ARM, self.now_ms)

    # ------------------------------------------------------------------ Jetson port
    def jetson_send(self, can_id, data):
        for t, alive in ((self.motion, self.motion_alive), (self.pedals, self.pedals_alive)):
            if alive:
                t.can_inject(BUS_DBW, can_id, data)
        self._note(can_id, data)

    def jetson_recv(self):
        out = list(self.jetson_rx)
        self.jetson_rx.clear()
        return out

    def _note(self, can_id, data):
        kind, d = dbw.decode(can_id, data)
        if kind:
            key = kind if kind != "mcu_heartbeat" else ("hb_motion" if can_id == dbw.C["ID_MCU_HB_MOTION"]
                                                        else "hb_pedals")
            self.last[key] = d

    # ------------------------------------------------------------------ main step
    def step(self, speed_mps, dt_ms=5):
        now = self.now_ms
        self.rail_on = self.loop.rail_on(now)
        self.epas.powered = self.rail_on
        self.kartech.powered = self.rail_on

        # Pedals inputs
        p = self.pedals
        for pin, lvl in self._pedal_pins().items():
            if pin in (PIN_BTN_ARM, PIN_BTN_ENGAGE, PIN_BTN_DISENG):
                lvl = self.dash.level(pin, now)
            p.set_pin(pin, lvl)
        adc_max = 4095
        t1 = self.throttle.v1_rest + self.driver_pedal * (self.throttle.v1_full - self.throttle.v1_rest)
        t2 = self.throttle.v2_rest + self.driver_pedal * (self.throttle.v2_full - self.throttle.v2_rest)
        p.set_analog(PIN_PEDAL_T1, t1 / 2.0 / 3.3 * adc_max)
        p.set_analog(PIN_PEDAL_T2, t2 / 2.0 / 3.3 * adc_max)

        # Run firmware
        if self.motion_alive:
            self.motion.run_ms(dt_ms)
        if self.pedals_alive:
            p.run_ms(dt_ms)

        # Route DBW frames (broadcast bus)
        for src, alive, other in ((self.motion, self.motion_alive, self.pedals),
                                  (self.pedals, self.pedals_alive, self.motion)):
            if not alive:
                continue
            for cid, ext, data in src.can_take_all(BUS_DBW):
                other.can_inject(BUS_DBW, cid, data, ext)
                self.jetson_rx.append((cid, data))
                self._note(cid, data)

        # EPAS bus
        if self.motion_alive:
            for cid, ext, data in self.motion.can_take_all(BUS_EPAS):
                self.epas.on_frame(now, cid, ext, data)
        dt = dt_ms / 1000.0
        self.epas.step(now, dt, speed_mps)
        for cid, ext, data in self.epas.tx(now):
            if self.motion_alive:
                self.motion.can_inject(BUS_EPAS, cid, data, ext)

        # GEM J1939 (read-only for us)
        if self.pedals_alive:
            bad = p.can_take_all(BUS_J1939)
            self.j1939_tx_violations += len(bad)
            for cid, ext, data in self.vcu.tx(now, speed_mps):
                p.can_inject(BUS_J1939, cid, data, ext)
            for cid, ext, data in p.can_take_all(BUS_KARTECH):
                self.kartech.on_frame(now, cid, ext, data)
        self.kartech.step(now, dt)
        for cid, ext, data in self.kartech.tx(now, self.tick):
            if self.pedals_alive:
                p.can_inject(BUS_KARTECH, cid, data, ext)

        # Throttle path: relay coil is fed from the Kilovac-switched rail
        self.relay_on = bool(p.get_pin(PIN_RELAY_COIL)) and self.rail_on
        pedal, v1, v2 = self.throttle.pedal(self.relay_on, p.dac_code(0x60), p.dac_code(0x61),
                                            self.driver_pedal, dt_ms)
        a_drive = self.throttle.drive_accel(pedal, speed_mps)

        # Phase-4 fail-engage brake: spring-applied when the rail drops
        if self.fail_engage_brake and not self.rail_on:
            self.parking_brake = min(1.0, self.parking_brake + dt / 0.3)
        else:
            self.parking_brake = 0.0
        brake = max(self.kartech.brake_frac, self.foot_brake, 0.85 * self.parking_brake)

        self.now_ms += dt_ms
        self.tick += 1
        return dict(road_angle=self.epas.road_angle_left_rad, a_drive=a_drive, brake=brake,
                    pedal=pedal, v1=v1, v2=v2)

    # ------------------------------------------------------------------ status
    def master_state(self):
        hb = self.last.get("hb_pedals")
        return hb["state"] if hb else None

    def status(self):
        es = self.last.get("estop_state", {})
        ss = self.last.get("steer_status", {})
        return dict(
            master=dbw.STATE_NAME.get(self.master_state(), "?"),
            motion=dbw.STATE_NAME.get(self.last.get("hb_motion", {}).get("state"), "?"),
            faults=dbw.faults_str(ss.get("fault_flags", 0) | self.last.get("throttle_status", {}).get("fault_flags", 0)),
            estop_loop=bool(es.get("estop_loop", 1)), rail=self.rail_on, relay=self.relay_on,
            epas_remote=self.epas.remote, kartech_engaged=self.kartech.clutch and self.kartech.motor,
            kartech_ignored=self.kartech.ignored_frames, throttle_fault=self.throttle.faulted,
            j1939_tx_violations=self.j1939_tx_violations,
        )

    def close(self):
        self.motion.close()
        self.pedals.close()
