"""GNSS (dual u-blox ZED-F9P, moving-baseline heading) + IMU SIMULATION.

The wire formats (geodesy, NMEA/UBX writers + parsers) live in gem_drive.gnss and
are shared with the cart; this module only models the receivers emitting them.
See gem_drive/gnss.py for antenna positions and the datum.

Error model per fix type (MODEL values from u-blox F9P spec sheet + typical
urban/canopy behaviour — calibrate against a logged FAU drive):
  RTK fixed  q=4   ~1.5 cm             needs NTRIP corrections + good sky
  RTK float  q=5   ~20-40 cm + drifting bias
  DGNSS/SBAS q=2   ~0.6 m + bias
  single     q=1   ~1.2 m + slowly drifting bias (1-3 m)
  no fix     q=0
"""
import math
from dataclasses import dataclass

import numpy as np

from gem_drive.gnss import *  # noqa: F401,F403
from gem_drive.gnss import ANT1_X, ANT2_X, ANT_Z, DATUM, _nmea, _ubx  # noqa: F401


# ---------------------------------------------------------------- sensor simulation
PROFILES = {
    # corrections: NTRIP available?  sky: base sky-quality 0..1 (canopy map lowers it locally)
    "rtk":      dict(corrections=True, sky=1.0, canopy_weight=0.0),
    "campus":   dict(corrections=True, sky=0.97, canopy_weight=0.40),
    "no_rtk":   dict(corrections=False, sky=0.9, canopy_weight=0.3),
    "outage":   dict(corrections=True, sky=0.95, canopy_weight=0.4, outage=(25.0, 20.0)),  # t0, dur (s)
    "no_ntrip": dict(corrections=True, sky=0.95, canopy_weight=0.4, ntrip_drop=(15.0, 60.0)),
}

SIGMA = {4: 0.012, 5: 0.25, 2: 0.6, 1: 1.2}
BIAS_SIG = {4: 0.0, 5: 0.35, 2: 0.8, 1: 1.6}
BIAS_TAU = {4: 1.0, 5: 30.0, 2: 60.0, 1: 120.0}


@dataclass
class GnssState:
    q: int = 1
    fix_timer: float = 0.0      # time spent with float conditions (fixed needs ~6 s)


class GnssSim:
    def __init__(self, profile="campus", rng=None, canopy_fn=None, rate_hz=10.0, latency_s=0.04):
        self.cfg = dict(PROFILES[profile])
        self.name = profile
        self.rng = rng or np.random.default_rng(0)
        self.canopy_fn = canopy_fn or (lambda x, y: 0.0)
        self.period = 1.0 / rate_hz
        self.latency = latency_s
        self.next_t = 0.0
        self.st = GnssState()
        self.bias = np.zeros(2)
        self.queue = []                  # (release_time, kind, payload)
        self.corr_age = 0.0

    def _corrections(self, t):
        if not self.cfg["corrections"]:
            return False
        d = self.cfg.get("ntrip_drop")
        return not (d and d[0] <= t < d[0] + d[1])

    def sky(self, t, x, y):
        o = self.cfg.get("outage")
        if o and o[0] <= t < o[0] + o[1]:
            return 0.0
        return float(np.clip(self.cfg["sky"] - self.cfg["canopy_weight"] * self.canopy_fn(x, y), 0, 1))

    def _fix_type(self, t, sky, dt):
        """RTK ambiguity model: a FIX needs good sky (>0.6) for a few seconds of
        convergence; brief obstructions (<1.5 s, a tree trunk) drop to FLOAT but keep
        the ambiguities, so the fix comes straight back. A long blockage loses them
        and the receiver must re-converge (cold ~8 s, warm ~3 s)."""
        corr = self._corrections(t)
        self.corr_age = 0.0 if corr else self.corr_age + dt
        corr_ok = corr or self.corr_age < 30          # F9P keeps RTK ~30 s on stale corrections
        st = self.st
        if not hasattr(st, "bad"):
            st.bad, st.ever_fixed = 0.0, False
        if sky < 0.12:
            q = 0
            st.bad += dt
        elif corr_ok and sky > 0.4:
            if sky > 0.6:
                st.fix_timer += dt
                st.bad = 0.0 if st.bad < 1.5 else st.bad
            else:
                st.bad += dt
            if st.bad >= 1.5:
                st.fix_timer, st.bad = 0.0, 0.0       # ambiguities lost
            need = 3.0 if st.ever_fixed else 8.0
            q = 4 if (sky > 0.6 and st.fix_timer > need) else 5
            st.ever_fixed |= q == 4
        else:
            st.bad += dt
            if st.bad >= 1.5:
                st.fix_timer = 0.0
            q = 2 if (corr_ok and sky > 0.25) else 1
        return q

    def step(self, t, pos, yaw, speed):
        """Call every sim step with ground truth (centre pos, yaw, speed). Returns the
        list of (kind, payload) messages whose latency has elapsed: kind in
        {'nmea', 'ubx'}."""
        out = [m[1:] for m in self.queue if m[0] <= t]
        self.queue = [m for m in self.queue if m[0] > t]
        if t + 1e-9 < self.next_t:
            return out
        dt = self.period if self.next_t > 0 else 0.0
        self.next_t = t + self.period
        c, s = math.cos(yaw), math.sin(yaw)
        ant1 = np.array([pos[0] + ANT1_X * c, pos[1] + ANT1_X * s])
        sky = self.sky(t, *ant1)
        q = self._fix_type(t, sky, dt)
        self.st.q = q
        if q:
            tau, bs = BIAS_TAU[q], BIAS_SIG[q]
            a = math.exp(-dt / tau) if dt else 0.0
            self.bias = a * self.bias + math.sqrt(max(0.0, 1 - a * a)) * bs * self.rng.standard_normal(2)
            sig = SIGMA[q] * (1 + 1.5 * (1 - sky))
            meas = ant1 + self.bias + sig * self.rng.standard_normal(2)
        else:
            sig, meas = 99.0, ant1
        lat, lon, alt = enu_to_geodetic(meas[0], meas[1], ANT_Z)
        nsat = int(np.clip(6 + 22 * sky, 0, 32)) if q else int(3 * sky / 0.12)
        hdop = 0.5 + 2.5 * (1 - sky)
        rel = []
        rel.append(("nmea", nmea_gga(t, lat, lon, alt, q, nsat, hdop, age=self.corr_age)))
        sog = speed + 0.03 * self.rng.standard_normal()
        cog = (90 - math.degrees(yaw) + 0.5 * self.rng.standard_normal()) % 360
        rel.append(("nmea", nmea_rmc(t, lat, lon, max(0.0, sog), cog, q > 0)))
        rel.append(("nmea", nmea_gst(t, sig * (1 + bool(BIAS_SIG.get(q))), sig * (1 + bool(BIAS_SIG.get(q))),
                                     2 * sig)))
        # moving baseline works on the two antennas' own carrier phase: no NTRIP needed
        if sky > 0.35:
            carr = 2 if sky > 0.55 else 1
            acc = 0.6 if carr == 2 else 3.0
            hdg = (90 - math.degrees(yaw) + acc * 0.5 * self.rng.standard_normal()) % 360
            rel.append(("ubx", ubx_relposned(int(t * 1000), 1.0 * math.cos(math.radians(hdg)),
                                             1.0 * math.sin(math.radians(hdg)), 0.0, hdg, acc, carr, True)))
        for kind, payload in rel:
            self.queue.append((t + self.latency, kind, payload))
        return out


class ImuSim:
    def __init__(self, rng, bias_dps=0.25, noise=0.01, rate_hz=100.0):
        self.rng = rng
        self.bias = math.radians(bias_dps) * rng.standard_normal()
        self.noise = noise
        self.period = 1.0 / rate_hz

    def read(self, yaw_rate):
        self.bias += 2e-5 * self.rng.standard_normal()
        return yaw_rate + self.bias + self.noise * self.rng.standard_normal()
