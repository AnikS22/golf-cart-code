# Procurement — cheapest path to a self-driving cart

Decided 2026-07-20. Goal: **get it done for the least money**, buying each part only
at the phase that needs it. Cross-checked against the UIUC GEM e4 reference platform
(same vehicle) and GEMstack (`github.com/krishauser/GEMstack`, MIT).

**Check FAU lab inventory before ordering anything** — a shelf Livox, RTX box, or IMU
deletes the biggest lines here.

## Locked decisions

- **Compute: Jetson family, defer the AGX Orin.** RC + bring-up runs on the **Yahboom
  Orin NX we already own** ($0). Buy the AGX Orin 64GB (~$2k) *only if/when* perception
  or Autoware actually saturates the NX — not before.
- **Cameras: USB (Arducam IMX477 USB3, ~$80 ea), not GMSL.** Works on the Yahboom now
  and on a future AGX. Removing GMSL removes the only reason to rush the AGX purchase.
- **DBW: keep our Teensy stack.** UIUC pays ~$10–15k for PACMod2; we bench-proved the
  same for ~$500 (EPAS18 + Kar-Tech + throttle DAC). This is our advantage — don't touch it.
- **Skip for now:** second (front) LiDAR, 4D radar, integrated Septentrio INS. The UIUC
  platform has all three; none are needed for a 3 mph campus shuttle. Grow-ins, not day-1.

## Buy sequence (spend as you reach each milestone)

| Milestone | Parts | ~$ |
|---|---|---|
| **First-light RC** (wheels off ground) | Kar-Tech linkage kit **1A0018A** — everything else owned | ~100 |
| **First autonomy** (mapping + Nav2) | Livox **Mid-360** (1,400) · 2× ArduSimple **simpleRTK2B** + 2× ANN-MB antennas (520) · Bosch **BNO086** IMU (25) · 3–5× **Arducam IMX477 USB3** (400) | ~2,350 |
| **Power tree** (after measuring pack V on cart) | DC-DC (Vicor 72V *or* Mean Well 48V) + logic supply + 5V rails + fuse block + Kilovac LEV200 | ~900 |
| **Deferred — buy only if needed** | AGX Orin 64GB (2,000) · VectorNav VN-100 (500) · front LiDAR · 4D radar · more cameras | — |

**~$100 to RC. ~$2,450 to a self-driving loop.** Order the Livox first (long lead time).

Two cart-visit measurements gate purchases — don't order around them blind:
**pack voltage (48 vs 72 V → DC-DC part)** and **J1939 diag-port location**. Both are
already on `CART_VISIT_DAY1.md`.

## Reuse from the reference (no license cost)

- **GEMstack** (MIT, ROS Noetic/Python): lift the *algorithms*, not the nodes — `mathutils`
  (control/transforms/dynamics) and the **pure-pursuit follower**. Port to ROS 2 Humble.
  Its PACMod hardware layer is not reusable (we have our own DBW) and we don't need it.
- **UIUC GEM e4 sensor set** validates our picks (Livox + surround cams + INS) and names
  the natural grow-ins (front Livox HAP, Smartmicro 4D radar, Septentrio AsteRx INS).
- ROS: UIUC/GEMstack are on **Noetic (ROS 1, EOL)**; we're on **ROS 2 Humble** — we're the
  more future-proof stack, so reuse is algorithm-level, not drop-in nodes.

## Sources
- UIUC GEM e4 hardware/software: publish.illinois.edu/robotics-autonomy-resources/gem-e4/
- GEMstack: github.com/krishauser/GEMstack (MIT)
