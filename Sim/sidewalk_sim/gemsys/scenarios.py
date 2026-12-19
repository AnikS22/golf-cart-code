"""Safety / operations scenarios: an operator timeline + injected hardware faults.

Every scenario starts the same way an operator would on the cart:
  t=1.0 ARM (dash) -> t=1.5 ENGAGE (pad X) with the deadman held.
`T` is when the event under test fires (the cart is cruising by then).
"""
T = 18.0

START = [(1.0, "arm"), (1.5, "engage")]


def _set(attr_path, value):
    def fn(sysm):
        obj = sysm
        *head, last = attr_path.split(".")
        for h in head:
            obj = getattr(obj, h)
        setattr(obj, last, value)
    return fn


SCENARIOS = {
    "nominal": dict(ops=START, faults=[], about="engage and drive the mission"),
    "soft_estop": dict(ops=START + [(T, "estop")], faults=[], expect_stop=True,
                       about="operator presses BACK (soft e-stop over DBW)"),
    "hw_estop": dict(ops=START + [(T, "hw_estop", True)], faults=[], expect_stop=True,
                     about="wireless e-stop opens the loop, Kilovac drops 12 V (Phase-1 cart: no spring brake)"),
    "hw_estop_phase4": dict(ops=START + [(T, "hw_estop", True)], faults=[], expect_stop=True, fail_brake=True,
                            about="same, with the Phase-4 fail-engage parking brake fitted"),
    "link_loss": dict(ops=START + [(T, "link", False)], faults=[], expect_stop=True,
                      about="gamepad out of range / unplugged for good"),
    "deadman": dict(ops=START + [(T, "deadman", False), (T + 6, "deadman", True)], faults=[],
                    about="deadman released for 6 s, then held again: stop, then resume"),
    "takeover": dict(ops=START + [(T, "steer", 0.6), (T, "throttle", 0.3), (T + 3, "steer", 0.0),
                                  (T + 3, "throttle", 0.0), (T + 3, "brake", 1.0), (T + 6, "brake", 0.0),
                                  (T + 6.5, "engage")], faults=[],
                     about="operator grabs the sticks (teleop), stops, hands back to autonomy"),
    "jetson_crash": dict(ops=START, faults=[(T, _set("jetson.alive", False))], expect_stop=True,
                         about="Jetson process dies: Teensy watchdogs must fault and brake"),
    "motion_hang": dict(ops=START, faults=[(T, _set("hw.motion_alive", False))], expect_stop=True,
                        about="steering MCU hangs: Pedals must see the missing heartbeat"),
    "wheel_grab": dict(ops=START, faults=[(T, _set("hw.epas.driver_torque_bits", 22.0)),
                                          (T + 1.0, _set("hw.epas.driver_torque_bits", 0.0))], expect_stop=True,
                       about="safety driver grabs the wheel: Motion's torque-override detection"),
    "brake_pedal": dict(ops=START, faults=[(T, _set("hw.foot_brake", 0.5)), (T + 2.0, _set("hw.foot_brake", 0.0))],
                        expect_stop=True, about="safety driver taps the brake pedal: firmware disengages"),
}
