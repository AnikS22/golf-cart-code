"""Plug in both Teensy 4.1s: find them, tell them apart, flash them, bench-check them.

    python -m gem_drive.teensy list                 # what is plugged in, and which role
    python -m gem_drive.teensy register             # first time: plug them in one at a time
    python -m gem_drive.teensy flash [motion|pedals|both]
    python -m gem_drive.teensy check [--can slcan:/dev/cu.usbmodemXXXX | --can can0]
    python -m gem_drive.teensy monitor              # both consoles, interleaved
    python -m gem_drive.teensy bringup [--can ...]  # wait for both -> flash -> check

How each board is identified (in order):
  1. its USB serial number is in the registry (Software/firmware/teensies.json),
  2. it is already running our firmware: the 1 Hz console line starts "[motion]" or "[pedals]".
A blank or foreign-firmware board is UNKNOWN until `register` names it. Flashing never
guesses: a board whose role is not known is not flashed.

Flashing one board while both are plugged in: opening a Teensy's port at 134 baud reboots
just that board into its HalfKay bootloader; `teensy_loader_cli -w` then writes the only
board in bootloader mode. Built images come from `pio run` in the firmware project.

The USB link is only for flashing and the console. The Jetson commands the Teensies over
CAN (500 kbit/s); `check --can` sends a DISENGAGED heartbeat (no commands, nothing moves)
and confirms both boards answer on the bus.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from . import protocol as dbw

TEENSY_VID = 0x16C0
PID_SERIAL = {0x0483, 0x0489, 0x048A, 0x0476}   # USB_SERIAL and its composite variants
ROLES = ("motion", "pedals")
FW_ROOT = Path(os.environ.get("GEM_FIRMWARE_DIR", Path(__file__).resolve().parents[2] / "firmware"))
REGISTRY = Path(os.environ.get("GEM_TEENSY_REGISTRY", FW_ROOT / "teensies.json"))

LINE_RE = re.compile(r"^\[(motion|pedals)\] (state=.*)$")
BOOT_RE = re.compile(r"^\[(motion|pedals)\] FW v(\S+)")
KV_RE = re.compile(r"(\w+)=(-?[0-9A-Fa-fx.]+)")


# ------------------------------------------------------------------------- data
@dataclass
class Board:
    port: str
    serial: str                       # USB serial number (unique per Teensy)
    role: str | None = None           # motion | pedals | None
    how: str = ""                     # registry | console | ""
    fw: str | None = None
    status: dict = field(default_factory=dict)

    def label(self):
        return f"{self.role or 'UNKNOWN':7s} {self.port}  usb-serial={self.serial}"


def load_registry() -> dict:
    try:
        return json.loads(REGISTRY.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def save_registry(reg: dict):
    REGISTRY.write_text(json.dumps(reg, indent=2) + "\n")


def parse_status(line: str):
    """'[motion] state=0 fault=0x88 ...' -> ('motion', {'state': 0, 'fault': 0x88, ...})"""
    m = LINE_RE.match(line.strip())
    if not m:
        return None
    out = {}
    for k, v in KV_RE.findall(m.group(2)):
        try:
            out[k] = int(v, 16) if v.lower().startswith("0x") else (float(v) if "." in v else int(v))
        except ValueError:
            pass
    return m.group(1), out


# ------------------------------------------------------------------- discovery
def usb_teensies() -> list[Board]:
    from serial.tools import list_ports
    out = []
    for p in list_ports.comports():
        if p.vid == TEENSY_VID and (p.pid in PID_SERIAL or p.pid is None):
            out.append(Board(port=p.device, serial=p.serial_number or "?"))
    # macOS lists each Teensy as cu.* and tty.*: keep cu.*
    seen, uniq = set(), []
    for b in sorted(out, key=lambda b: ("/cu." not in b.port, b.port)):
        if b.serial not in seen:
            seen.add(b.serial)
            uniq.append(b)
    return uniq


def listen(port: str, seconds: float, send: bytes | None = None) -> list[str]:
    """Read console lines from one Teensy for `seconds`."""
    import serial
    lines = []
    try:
        with serial.serial_for_url(port, 115200, timeout=0.1, write_timeout=0.5) as s:
            if send:
                try:
                    s.write(send)
                except serial.SerialTimeoutException:
                    lines.append(f"!! {port}: console not accepting input")
            buf = b""
            t_end = time.monotonic() + seconds
            while time.monotonic() < t_end:
                buf += s.read(512)
                *done, buf = buf.split(b"\n")
                lines += [d.decode("ascii", "replace").rstrip("\r") for d in done]
    except (OSError, serial.SerialException) as e:
        lines.append(f"!! {port}: {e}")
    return lines


def identify(boards: list[Board], seconds=2.5) -> list[Board]:
    reg = load_registry()
    for b in boards:
        if b.serial in reg:
            b.role, b.how = reg[b.serial], "registry"
        for ln in listen(b.port, seconds):
            if (m := BOOT_RE.match(ln)):
                b.fw = m.group(2)
            if (p := parse_status(ln)):
                role, st = p
                b.status = st
                if b.role is None:
                    b.role, b.how = role, "console"
                elif b.role != role:
                    b.how = f"registry says {b.role}, console says {role}!"
    return boards


def by_role(boards):
    return {b.role: b for b in boards if b.role in ROLES}


# ------------------------------------------------------------------- flashing
def _pio():
    return shutil.which("pio") or shutil.which("platformio")


def build(role: str) -> Path:
    proj = FW_ROOT / f"{role}_teensy"
    pio = _pio()
    if not pio:
        sys.exit("PlatformIO not found: pip install platformio")
    print(f"[build] {role}: pio run -d {proj}")
    subprocess.run([pio, "run", "-d", str(proj)], check=True)
    hexf = proj / ".pio" / "build" / f"{role}_teensy" / "firmware.hex"
    if not hexf.exists():
        sys.exit(f"build produced no {hexf}")
    return hexf


def _loader():
    for c in (shutil.which("teensy_loader_cli"),
              Path.home() / ".platformio/packages/tool-teensy/teensy_loader_cli"):
        if c and Path(c).exists():
            return str(c)
    sys.exit("teensy_loader_cli not found (brew install teensy_loader_cli, or apt install teensy-loader-cli)")


def flash_one(board: Board, hexf: Path):
    import serial
    print(f"[flash] {board.role} on {board.port}: rebooting into bootloader (134-baud touch)")
    try:
        serial.Serial(board.port, 134).close()
    except (OSError, serial.SerialException):
        pass       # the port vanishes as the board reboots; expected
    time.sleep(0.5)
    r = subprocess.run([_loader(), "--mcu=TEENSY41", "-w", "-v", str(hexf)], timeout=60)
    if r.returncode:
        sys.exit(f"teensy_loader_cli failed for {board.role}. If the board never entered the "
                 "bootloader, press its white program button once and rerun.")
    # wait for it to come back as a serial device with the same USB serial number
    t_end = time.monotonic() + 15
    while time.monotonic() < t_end:
        for b in usb_teensies():
            if b.serial == board.serial:
                board.port = b.port
                print(f"[flash] {board.role} back on {b.port}")
                return board
        time.sleep(0.3)
    sys.exit(f"{board.role} did not re-enumerate after flashing")


# ------------------------------------------------------------------- checks
def _expect(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}{('  ' + detail) if detail else ''}")
    return ok


def check_consoles(boards: dict, seconds=4.0) -> bool:
    """Boot + console sanity for whatever is plugged in. Bench faults are reported, not failed:
    with no EPAS/brake/E-stop loop/Jetson on the bus, timeouts are expected."""
    ok = True
    res = {}
    ths = [threading.Thread(target=lambda r=r, b=b: res.__setitem__(r, listen(b.port, seconds, b"s\n" if r == "pedals" else None)))
           for r, b in boards.items()]
    [t.start() for t in ths]
    [t.join() for t in ths]
    for role in ROLES:
        print(f"{role}:")
        if role not in boards:
            ok &= _expect("plugged in", False)
            continue
        lines = res.get(role, [])
        stats = [p[1] for ln in lines if (p := parse_status(ln)) and p[0] == role]
        ok &= _expect("console alive (1 Hz status)", len(stats) >= max(2, int(seconds) - 2),
                      f"{len(stats)} lines in {seconds:.0f} s")
        boots = [ln for ln in lines if BOOT_RE.match(ln)]
        ok &= _expect("no reboot loop", len(boots) == 0, f"{len(boots)} boot banners while listening" if boots else "")
        if not stats:
            continue
        st = stats[-1]
        s = st.get("state", -1)
        flt = st.get("fault", 0)
        _expect("master state", s in dbw.STATE_NAME, f"{dbw.STATE_NAME.get(s, s)}; faults: {dbw.faults_str(flt)}")
        if role == "pedals":
            ok &= _expect("throttle relay de-energized (stock pedal in control)", st.get("relay") == 0,
                          f"relay={st.get('relay')}")
            ok &= _expect("DBW throttle at 0", st.get("thr") == 0, f"thr={st.get('thr')}")
            print(f"  [info] E-stop loop {'closed' if st.get('estop_ok') else 'OPEN (expected on the bench)'};"
                  f" J1939 speed {st.get('v_speed')} mph, gear {st.get('gear')}")
        else:
            print(f"  [info] jetson_hb_age={st.get('jetson_hb_age')} ms  epas_err={st.get('epas_err')}"
                  f"  steer measured_raw={st.get('measured_raw')}")
        for ln in lines:
            if ln.startswith("[FAULT]") or "FAIL" in ln or ln.startswith("!!"):
                print(f"  [note] {ln}")
    return ok


def check_can(spec: str, seconds=3.0) -> bool:
    """Send a DISENGAGED Jetson heartbeat (no commands) and check both boards answer."""
    from .dbw import JetsonDBW
    from .hwio import SocketCanBus
    iface, _, chan = spec.partition(":") if ":" in spec else ("socketcan", "", spec)
    print(f"CAN ({iface} {chan}, 500 kbit/s):")
    bus = SocketCanBus(chan, interface=iface)
    try:
        if bus.other_heartbeat_present():
            print("  [FAIL] another Jetson heartbeat (0x100) is already on the bus; stop it first")
            return False
        j = JetsonDBW(bus)
        t_end = time.monotonic() + seconds
        while time.monotonic() < t_end:
            j.step(0.0)
            time.sleep(0.005)
        seen = sorted(j.rx_ms)
        ok = _expect("frames received from the Teensies", bool(seen), ", ".join(seen) or "none")
        ok &= _expect("E-stop/master state frame (Pedals)", "estop_state" in j.state,
                      dbw.STATE_NAME.get(j.master_state(), "-"))
        ok &= _expect("steering status (Motion)", "steer_status" in j.state)
        hbs = [k for k in seen if k.startswith("hb_")]
        ok &= _expect("both MCU heartbeats", len(hbs) >= 2, ", ".join(hbs))
        print(f"  [info] tx errors: {bus.tx_errors}")
        return ok
    finally:
        bus.close()


# ------------------------------------------------------------------- commands
def cmd_list(a):
    boards = identify(usb_teensies())
    if not boards:
        print("no Teensy on USB")
    for b in boards:
        st = b.status
        extra = f"state={dbw.STATE_NAME.get(st.get('state'), '?')} faults={dbw.faults_str(st.get('fault', 0))}" if st else "no console output"
        print(f"{b.label()}  [{b.how or 'unidentified'}] fw={b.fw or '?'}  {extra}")
    return boards


def _wait_new(known: set, prompt: str) -> Board:
    print(prompt)
    while True:
        new = [b for b in usb_teensies() if b.serial not in known]
        if new:
            return new[0]
        time.sleep(0.3)


def cmd_register(a):
    """Name each board by plugging them in one at a time."""
    if usb_teensies():
        print("Unplug both Teensies (USB), then press Enter.")
        input()
        while usb_teensies():
            time.sleep(0.3)
    reg = load_registry()
    known = set()
    for role in ROLES:
        b = _wait_new(known, f"Plug in the {role.upper()} Teensy "
                             f"({'steering box' if role == 'motion' else 'pedals box'}) ...")
        reg = {k: v for k, v in reg.items() if v != role}
        reg[b.serial] = role
        known.add(b.serial)
        print(f"  {role} = usb-serial {b.serial} on {b.port}")
    save_registry(reg)
    print(f"saved {REGISTRY}")


def _targets(which):
    return ROLES if which == "both" else (which,)


def cmd_flash(a):
    roles = by_role(identify(usb_teensies()))
    todo = _targets(a.which)
    missing = [r for r in todo if r not in roles]
    if missing:
        sys.exit(f"not identified: {', '.join(missing)}. Run `python -m gem_drive.teensy register` first.")
    hexes = {r: build(r) for r in todo}
    for r in todo:
        flash_one(roles[r], hexes[r])
    time.sleep(1.5)
    return roles


def cmd_check(a):
    roles = by_role(identify(usb_teensies(), seconds=1.5))
    ok = check_consoles(roles, a.seconds)
    if a.can:
        ok &= check_can(a.can)
    print("\nBENCH CHECK:", "PASS" if ok else "FAIL")
    return ok


def cmd_monitor(a):
    import serial
    roles = by_role(identify(usb_teensies(), seconds=1.5))
    if not roles:
        sys.exit("no identified Teensy")

    def pump(role, port):
        with serial.Serial(port, 115200, timeout=0.2) as s:
            while True:
                ln = s.readline()
                if ln:
                    print(f"{role:6s}| {ln.decode('ascii', 'replace').rstrip()}", flush=True)
    for r, b in roles.items():
        threading.Thread(target=pump, args=(r, b.port), daemon=True).start()
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


def cmd_bringup(a):
    print("Waiting for both Teensies on USB (Ctrl-C to stop) ...")
    while True:
        roles = by_role(identify(usb_teensies(), seconds=1.5))
        if all(r in roles for r in ROLES):
            break
        unknown = [b for b in usb_teensies() if b.serial not in load_registry()]
        if len(usb_teensies()) >= 2 and unknown and not roles:
            sys.exit("two Teensies found but their roles are unknown: run `register` first")
        time.sleep(1.0)
    for b in roles.values():
        print("  found", b.label(), f"[{b.how}]")
    if not a.no_flash:
        a.which = "both"
        cmd_flash(a)
    ok = cmd_check(a)
    sys.exit(0 if ok else 1)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="gem_drive.teensy", description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list")
    sub.add_parser("register")
    f = sub.add_parser("flash")
    f.add_argument("which", nargs="?", default="both", choices=("motion", "pedals", "both"))
    for name in ("check", "bringup"):
        c = sub.add_parser(name)
        c.add_argument("--can", help="'can0' (SocketCAN) or 'slcan:/dev/cu.usbmodemXXXX' / 'gs_usb:0'")
        c.add_argument("--seconds", type=float, default=4.0)
        if name == "bringup":
            c.add_argument("--no-flash", action="store_true")
    sub.add_parser("monitor")
    a = ap.parse_args(argv)
    {"list": cmd_list, "register": cmd_register, "flash": cmd_flash, "check": cmd_check,
     "monitor": cmd_monitor, "bringup": cmd_bringup}[a.cmd](a)


if __name__ == "__main__":
    main()
