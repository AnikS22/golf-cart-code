"""DBW CAN protocol for Python, read from the firmware's own header.

IDs, periods, fault bits and enums come from Software/firmware/common/include/
dbw_can_protocol.h at import time, so the sim can never drift from the firmware.
Payload layouts mirror the header's packed structs (each asserted to be 8 bytes).
"""
import os
import re
import struct
from pathlib import Path


def _find_header():
    env = os.environ.get("GEM_DBW_HEADER")
    if env:
        return Path(env)
    # Software/gem_drive/gem_drive/protocol.py -> Software/firmware/common/include/
    return Path(__file__).resolve().parents[2] / "firmware" / "common" / "include" / "dbw_can_protocol.h"


HEADER = _find_header()

_src = HEADER.read_text()
C = {m.group(1): int(m.group(2), 0)
     for m in re.finditer(r"#define\s+(\w+)\s+\(?(0x[0-9A-Fa-f]+|\d+)U?\)?", _src)}
C.update({m.group(1): 1 << int(m.group(2))
          for m in re.finditer(r"#define\s+(FAULT_\w+)\s+\(1U\s*<<\s*(\d+)\)", _src)})
C.update({m.group(1): int(m.group(2))
          for m in re.finditer(r"(MASTER_STATE_\w+|GEAR_\w+)\s*=\s*(\d+)", _src)})

DISENGAGED, ARMED, ACTIVE, FAULT = (C["MASTER_STATE_DISENGAGED"], C["MASTER_STATE_ARMED"],
                                    C["MASTER_STATE_ACTIVE"], C["MASTER_STATE_FAULT"])
STATE_NAME = {DISENGAGED: "DISENGAGED", ARMED: "ARMED", ACTIVE: "ACTIVE", FAULT: "FAULT"}
FAULT_NAMES = {v: k[6:] for k, v in C.items() if k.startswith("FAULT_")}

# struct layouts (little-endian, packed) — field names as in the header
LAYOUT = {
    "jetson_heartbeat": ("<IBBH", ("counter", "state", "reserved", "crc")),
    "steer_cmd": ("<hHB3x", ("angle_decideg", "max_rate_decideg_s", "enable")),
    "steer_status": ("<hhBBH", ("angle_decideg", "motor_current_mA", "fault_flags", "epas_state",
                                "epas_error_code")),
    "steer_torque_raw": ("<BBBB4x", ("torque_a_raw", "torque_b_raw", "epas_status_flags",
                                     "epas_limit_flags")),
    "throttle_cmd": ("<HB5x", ("throttle_permil", "enable")),
    "throttle_status": ("<HHBB2x", ("dac1_mV", "dac2_mV", "relay_state", "fault_flags")),
    "brake_cmd": ("<HB5x", ("brake_permil", "enable")),
    "brake_status": ("<HHB3x", ("actuator_pos_mm_x10", "actuator_current_mA", "fault_flags")),
    "estop_state": ("<BBBBB3x", ("estop_loop", "brake_pedal", "wheel_torque_override", "dash_switch",
                                 "master_state")),
    "mcu_heartbeat": ("<IB3x", ("counter", "state")),
    "vehicle_state": ("<HBHB2x", ("speed_mph_x100", "gear", "traction_voltage_x10", "j1939_link_state")),
}
for _n, (_f, _names) in LAYOUT.items():
    assert struct.calcsize(_f) == 8, _n
    for _fld in _names:   # drift check: every field must exist in the C header
        assert _fld == "reserved" or re.search(rf"\b{_fld}\b", _src), f"{_n}.{_fld} not in {HEADER.name}"

BY_ID = {
    C["ID_JETSON_HEARTBEAT"]: "jetson_heartbeat", C["ID_STEER_CMD"]: "steer_cmd",
    C["ID_STEER_STATUS"]: "steer_status", C["ID_STEER_TORQUE_RAW"]: "steer_torque_raw",
    C["ID_THROTTLE_CMD"]: "throttle_cmd", C["ID_THROTTLE_STATUS"]: "throttle_status",
    C["ID_BRAKE_CMD"]: "brake_cmd", C["ID_BRAKE_STATUS"]: "brake_status",
    C["ID_ESTOP_STATE"]: "estop_state", C["ID_MCU_HB_MOTION"]: "mcu_heartbeat",
    C["ID_MCU_HB_PEDALS"]: "mcu_heartbeat", C["ID_VEHICLE_STATE"]: "vehicle_state",
}


def pack(kind, **fields):
    fmt, names = LAYOUT[kind]
    return struct.pack(fmt, *(int(fields.get(n, 0)) for n in names))


def unpack(kind, data):
    fmt, names = LAYOUT[kind]
    return dict(zip(names, struct.unpack(fmt, bytes(data)[:8])))


def decode(can_id, data):
    kind = BY_ID.get(can_id)
    return (kind, unpack(kind, data)) if kind else (None, None)


def crc16_ccitt(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) — what the header specifies for the HB."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def faults_str(flags):
    return "|".join(n for bit, n in sorted(FAULT_NAMES.items()) if flags & bit) or "-"
