"""Load the real Teensy firmwares (compiled for the host by sil/build_sil.sh) and run them.

Each `Teensy` is one independent firmware image with its own virtual clock, pins,
CAN controllers and USB console. A power cycle (`Teensy.power_cycle()`) loads a
fresh copy of the library so every global is re-initialised — the SIL equivalent
of the key cycle that clears the firmware's sticky FAULT.
"""
import ctypes
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parent.parent
SIL_DIR = SIM_ROOT / "sil"
BUILD = SIL_DIR / "build"
FW_DIR = SIM_ROOT.parent.parent / "Software" / "firmware"

SOURCES = {
    "motion": [FW_DIR / "motion_teensy/src/main.cpp"],
    "pedals": [FW_DIR / "pedals_teensy/src/main.cpp"],
}
COMMON = [FW_DIR / "common/include/dbw_can_protocol.h", FW_DIR / "common/include/kartech_brake.h",
          *(SIL_DIR / "hal").glob("*")]


def ensure_built():
    """Rebuild the SIL libraries if any firmware / HAL source is newer than them."""
    libs = [BUILD / f"lib{n}.so" for n in SOURCES]
    srcs = [p for v in SOURCES.values() for p in v] + COMMON
    newest = max(p.stat().st_mtime for p in srcs)
    if all(l.exists() and l.stat().st_mtime >= newest for l in libs):
        return
    r = subprocess.run(["bash", str(SIL_DIR / "build_sil.sh")], capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError("SIL firmware build failed:\n" + r.stderr[-4000:])


class Teensy:
    def __init__(self, name, log_path=None):
        ensure_built()
        self.name = name
        self.log_path = log_path
        self._log = open(log_path, "w") if log_path else None
        self._tmpdir = tempfile.mkdtemp(prefix=f"sil_{name}_")
        self._gen = 0
        self.lib = None
        self.power_cycle()

    def power_cycle(self):
        """Fresh image (all globals reset) then setup(). Mirrors a 12 V key cycle."""
        self._gen += 1
        dst = Path(self._tmpdir) / f"lib{self.name}_{self._gen}.so"
        shutil.copy(BUILD / f"lib{self.name}.so", dst)
        lib = ctypes.CDLL(str(dst), mode=os.RTLD_LOCAL)
        lib.sil_millis.restype = ctypes.c_uint32
        lib.sil_run_ms.argtypes = [ctypes.c_uint32]
        lib.sil_set_pin.argtypes = [ctypes.c_int, ctypes.c_int]
        lib.sil_get_pin.argtypes = [ctypes.c_int]
        lib.sil_set_analog.argtypes = [ctypes.c_int, ctypes.c_int]
        lib.sil_dac_code.argtypes = [ctypes.c_int]
        lib.sil_can_inject.argtypes = [ctypes.c_int, ctypes.c_uint32, ctypes.c_int, ctypes.c_int,
                                       ctypes.c_char_p]
        lib.sil_can_take.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_uint32),
                                     ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
                                     ctypes.c_char_p]
        lib.sil_serial_take.argtypes = [ctypes.c_char_p, ctypes.c_int]
        lib.sil_serial_feed.argtypes = [ctypes.c_char_p]
        self.lib = lib
        self._id, self._ext, self._len = ctypes.c_uint32(), ctypes.c_int(), ctypes.c_int()
        self._buf = ctypes.create_string_buffer(8)
        self._sbuf = ctypes.create_string_buffer(65536)
        self.booted = False
        if self._log:
            self._log.write(f"\n===== power on (gen {self._gen}) =====\n")

    def boot(self, pins=None):
        """Set input pins as the harness would hold them at power-on, then run setup()."""
        for pin, val in (pins or {}).items():
            self.lib.sil_set_pin(pin, val)
        self.lib.sil_boot()
        self.booted = True

    # --- time ---
    def run_ms(self, ms):
        self.lib.sil_run_ms(ms)
        self._drain_console()

    @property
    def millis(self):
        return self.lib.sil_millis()

    # --- pins / DAC ---
    def set_pin(self, pin, val):
        self.lib.sil_set_pin(pin, 1 if val else 0)

    def get_pin(self, pin):
        return self.lib.sil_get_pin(pin)

    def set_analog(self, pin, counts):
        self.lib.sil_set_analog(pin, int(counts))

    def dac_code(self, addr):
        return self.lib.sil_dac_code(addr)

    # --- CAN ---
    def can_inject(self, bus, can_id, data, ext=False):
        data = bytes(data)
        self.lib.sil_can_inject(bus, can_id, int(ext), len(data), data)

    def can_take_all(self, bus):
        out = []
        while self.lib.sil_can_take(bus, ctypes.byref(self._id), ctypes.byref(self._ext),
                                    ctypes.byref(self._len), self._buf):
            out.append((self._id.value, bool(self._ext.value), self._buf.raw[:self._len.value]))
        return out

    # --- console ---
    def serial_write(self, text):
        self.lib.sil_serial_feed(text.encode())

    def _drain_console(self):
        n = self.lib.sil_serial_take(self._sbuf, len(self._sbuf))
        if n:
            txt = self._sbuf.value.decode(errors="replace")
            self.console_tail = (getattr(self, "console_tail", "") + txt)[-4000:]
            if self._log:
                self._log.write(txt.replace("\r\n", "\n"))

    def close(self):
        if self._log:
            self._log.close()
        shutil.rmtree(self._tmpdir, ignore_errors=True)
