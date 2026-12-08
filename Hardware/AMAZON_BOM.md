# Amazon-only BOM — complete self-driving cart (outdoor build)

Constraint: **100% of this must be purchasable on Amazon.** Where a spec'd part isn't sold
there, an Amazon-available equivalent is substituted and marked (VN-100 → BNO086; Kar-Tech
linkage kit → DIY rod-end linkage; ZED 2i → RealSense D455).

Search the **bold** term on Amazon. Prices approximate. Buy the sensors/compute against FAU
inventory first — a shelf Livox or Orin deletes the biggest lines.

## Three safety / weather rules — do not violate

1. **EV contactor** (E-stop kill path) and **CAN transceivers** carry counterfeit risk on
   Amazon. Buy the named brand (Albright/Kilovac, Waveshare, Blue Sea) — not the cheapest
   no-name listing. Contactor must be rated **≥ pack voltage AND ≥ pack current**.
2. **Measure pack voltage on the cart (48 V vs 72 V) BEFORE ordering the voltage reducer.**
3. **Outdoor rules:** every wire into every box gets a **cable gland + drip loop**; the
   compute box is **vented, not sealed** (sealed + FL sun = cooked Jetson); **no glass/acrylic
   in front of a depth camera** (kills stereo) — shield cameras under the roofline instead.

---

## LiDAR — 3D, ONE unit (NOT 2D)

A 2D lidar sees one flat plane: it can't localize (Autoware NDT needs a 3D cloud), can't see a
curb, a child, or a pothole. You need one **3D dome** lidar. The Mid-360 is 360°×40 m, IP67,
built-in IMU, and the best-supported unit in ROS 2 / Autoware.

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Livox Mid-360** (Livox store / authorized seller) | 1 | 1,400 | 3D, IP67, ships with its power+Ethernet converter cable |
| *(fallback if Mid-360 delisted)* **Unitree LiDAR L2** | — | 900 | Also 3D 360°. **Never substitute an RPLidar — that's 2D.** |

Mounts on a **riser above the roofline** so the roof doesn't clip its lower FOV. Connects to
the Jetson via **100 Mbps Ethernet** (its converter box breaks out RJ45 + 9–27 V power).

## Compute

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Samsung 990 Pro 2TB NVMe** | 1 | 150 | Jetson storage |
| **Samsung EVO 256GB microSD** | 1 | 25 | Jetson boot |
| **Noctua NF-A6x25 5V fan** + heatsink | 1 | 25 | Active cooling (FL heat) |
| *(own the Yahboom Orin NX — safety + DBW compute)* | — | 0 | |
| **USB 3.0 → Gigabit Ethernet adapter** | 1 | 15 | Dedicated NIC for the lidar so its bursts don't fight camera traffic |
| **Indoor Cat6 3 ft** | 2 | 10 | Jetson ↔ PoE switch, switch ↔ lidar |
| **NVIDIA Jetson AGX Orin 64GB Dev Kit** | 1 | 2,000 | **DEFER** — perception/Autoware host, buy when NX saturates |

> **Networking:** the 8-port PoE switch (in Cameras) is your whole network hub — 4 cameras +
> lidar + Jetson uplink. Use a standard **802.3af/at auto-negotiating** switch (NOT passive
> PoE) so the non-PoE Livox plugs into any port safely.

## Cameras

Architecture: **1 front depth + 4 corner surround.** Lidar does geometry; cameras do semantics
(signs, lane paint, object class). **Start with the front cam only** — the 4 corners are a
Phase-2 grow-in.

**Front — keep the RealSense** (metal housing, synced RGB-D + IMU, primary forward sensor):

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Intel RealSense D455** | 1 | 420 | Front. Stereo works in sunlight, built-in IMU. **Shield under roof overhang — never behind glass.** |
| **USB 3.0 active optical cable (AOC) 5 m** | 1 | 30 | Front D455 → Jetson (passive USB3 dies past ~3 m) |
| **USB cable strain-relief clamp / P-clip set** | 1 | 12 | Vibration unseats USB — clamp the plug |

**Corners — outdoor PoE IP cameras, NOT bare Arducam modules.** Arducam USB modules are
hobby-grade (bare PCB, 0–50 °C, flimsy USB plug) and won't survive a vehicle roof. PoE IP
cams are IP66-sealed, metal, wide-temp, and give power+data on one rugged Cat6:

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Outdoor PoE IP camera, IP66/IP67, 4-5MP, RTSP** | 4 | 220 | Reolink / Amcrest / Hikvision-OEM. **Confirm RTSP-enabled.** Metal, sealed, wide-temp |
| **8-port unmanaged PoE switch** | 1 | 60 | Powers + streams all 4 cams over Cat6. Lives in the vented compute box |
| **Outdoor (UV) Cat6 25 ft** | 2 | 24 | One run per camera (plus the 2 already listed for lidar/spare) |
| **Waterproof RJ45 coupler + locking boots (IP67)** | 1 | 16 | Seal + strain-relieve every camera RJ45 |

> **Why PoE wins here:** one sealed Cat6 per camera replaces the whole fragile USB3 chain
> (hub + active-optical cables + 5 V rail) — more durable AND fewer parts. Tradeoffs: RTSP/
> H.264 adds ~150 ms latency and rolling shutter — fine for semantic surround at 15 mph, since
> the lidar (not the corner cams) does geometry and anything time-critical. ROS 2 ingests RTSP
> via gstreamer.

## GNSS / RTK / IMU

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **SparkFun GPS-RTK-SMA (u-blox ZED-F9P)** | 2 | 300 | Rover + heading (dual-F9P moving baseline) |
| **u-blox multiband GNSS antenna (ANN-MB, 5 m SMA)** | 2 | 120 | ≥40 cm apart on the mast, clear sky |
| **SMA male-female RG316 extension 3 ft** | 2 | 16 | Only if the 5 m antenna lead won't reach the board |
| **Adafruit BNO085/BNO086 9-DOF IMU** | 1 | 25 | EKF IMU. Substitute for VN-100 |
| **Silicone anti-vibration standoff / M3 rubber isolator** | 1 | 10 | **Mount IMU vibration-isolated near cart CoG** — hard-mounting gives garbage |
| **4G/LTE USB modem or mobile hotspot** | 1 | 60 | **RTK needs NTRIP corrections to get cm-fix** — no internet, no fix. Also carries telemetry |

> **RTK reality:** a lone F9P gives ~1–2 m GPS, not centimeters. Cm accuracy needs an **NTRIP
> correction stream** — most of Florida is covered free by the **FDOT/NOAA CORS** network. The
> cart needs internet in the field (campus Wi-Fi or this LTE hotspot) to pull it.

## Drive-by-wire (already owned — NOT re-listed)

The DBW electronics — 2× Teensy 4.1, Waveshare CAN boards/transceivers, ISO1042 J1939 tap,
USB-CAN adapter, termination resistors — are all in hand from bench bring-up. **Not on this
list.** They get weatherproofed *inside the vented compute enclosure* (see Enclosures). The
only thing worth buying:

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Teensy 4.1** | 1 | 35 | **Spare** — a $35 board shouldn't be what grounds the cart |

## Wires / connectors (outdoor-grade)

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **CAN bus cable 120 Ω twisted pair 22 AWG** | 1 | 25 | Shielded, for noise immunity |
| **Cat6 OUTDOOR (UV/direct-burial) 25 ft** | 2 | 24 | Lidar Ethernet + spare |
| **RJ45 waterproof coupler (IP67)** | 2 | 14 | Inline Ethernet joins |
| **22 AWG stranded hookup wire kit** | 1 | 18 | |
| **Deutsch DT connector + crimp tool kit** | 1 | 45 | Every weather-facing plug that must unmate |
| **Heat-shrink tubing assortment (adhesive-lined)** | 1 | 14 | Adhesive-lined = seals moisture |
| **Self-fusing silicone tape** | 1 | 10 | Waterproof any outdoor connector |
| **Dielectric grease** | 1 | 8 | Every outdoor connector + gland |
| **Split wire loom 1/2" + 1" + spiral wrap** | 1 | 18 | |
| **UV-resistant (black) zip ties + adhesive mounts** | 1 | 14 | White ties rot in FL sun |

## Enclosures & weatherproofing (NEW — the outdoor spine)

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **IP65 vented electronics enclosure ~300×200×150 mm** | 1 | 45 | **Compute box** — Jetson + hub + Teensies. Mount in shade/under seat |
| **IP66 waterproof enclosure vent (Gore-style) or louver + filter** | 2 | 18 | Lets heat out, keeps rain out — required for the compute box |
| **80 mm 5V enclosure fan + finger guard** | 2 | 16 | Airflow through the vented box |
| **IP66 junction box ~150×100 mm** | 1 | 15 | Roofline hub / camera wiring junction |
| **Cable gland assortment PG7/PG9/PG11/PG13.5 (waterproof)** | 1 | 16 | **One per wire entering any box** |
| **Silica-gel desiccant packs (rechargeable)** | 1 | 10 | Kills condensation inside boxes |
| **Aluminum angle bracket stock (camera visor/hood)** | 1 | 15 | Small visor over each lens — rain/glare shield |
| **Clear silicone sealant (neutral-cure)** | 1 | 8 | Seal gland threads + box seams |

## Mounting / structure

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **2040 aluminum extrusion 1 m** | 2 | 40 | Main sensor bar (2040 > 2020 for stiffness under vibration) |
| **2020 aluminum extrusion 0.5 m** | 4 | 32 | Camera arms + lidar riser |
| **2020/2040 drop-in T-slot nuts M5 (spring-ball, 50-pk)** | 1 | 14 | **Drop-in** so you add brackets without disassembling the frame |
| **2020 slide-in T-nuts M5 (50-pk)** | 1 | 10 | For end-loaded joints |
| **M5 button-head bolt assortment (8–20 mm)** | 1 | 15 | Pairs with the T-nuts |
| **2020/2040 corner + gusset brackets (assorted)** | 1 | 28 | 90° frame joints |
| **2020/2040 end caps** | 1 | 10 | Cap open extrusion ends |
| **U-bolt clamps (fit roof strut OD)** | 4 | 20 | Attach frame to cart roof struts — **no drilling** |
| **Aluminum L-bracket / flat plate assortment** | 1 | 20 | Extrusion → U-bolt / roof adapters |
| **Silicone anti-vibration isolator mounts M5 (set)** | 1 | 14 | **Between lidar/sensors and frame** — isolate vibration |
| **Adjustable lockable ball camera mount** | 6 | 66 | Aim, then lock hard — plain ball mounts drift outdoors |
| **12V 30A regulated bench power supply** | 1 | 40 | Bench bring-up before it's on the cart |

## Power

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Golf-cart voltage reducer 48V/72V→12V 30A** | 1 | 55 | **Pick 48 or 72 V AFTER measuring the pack** |
| **12V→5V 10A buck converter** | 2 | 20 | Sensor/hub 5 V rails |
| **LiTime / Ampere Time 12V 100Ah LiFePO4** | 1 | 200 | UPS / surge buffer for the compute rail |
| **Blue Sea fuse block + ANL fuse kit** | 1 | 60 | Distribution — genuine Blue Sea |
| **Kilovac LEV200 / Albright SW180 EV contactor (match pack V)** | 1 | 110 | E-stop kill path — **rated ≥ pack V/current, reputable brand** |
| **Mushroom-head E-stop switch (IP65)** | 2 | 22 | Main + spare, weatherproof |
| **Anderson Powerpole + XT60 connector kit** | 1 | 30 | 12 V distribution / battery |
| **Inline blade fuse holders + ATC fuse kit** | 1 | 14 | Per-branch protection |
| **Ring terminal + heat-shrink crimp kit** | 1 | 16 | Fuse block / battery / ground bus |

## Safety & visibility (autonomous vehicle — do not skip; campus Risk Mgmt will require it)

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **Wireless remote E-stop relay kit (12V)** | 1 | 30 | Chase-person kill — drops the contactor coil from a distance. Wire **in series** with the hardware E-stop loop, never replacing it |
| **Amber LED strobe / beacon (12V, magnetic)** | 1 | 25 | "This is autonomous" marker — typically mandated for campus AVs |
| **Backup alarm / motion beeper (12V, 87 dB)** | 1 | 15 | Audible warning whenever the cart is moving |
| **Flyback diode (1N5408 / diode kit)** | 1 | 8 | Across the contactor coil — protects the driver when the coil de-energizes |

## Brake linkage (DIY — Kar-Tech 1A0018A not on Amazon)

| Item | Qty | ~$ | Note |
|---|---|---|---|
| **M8 rod end / Heim joint set** | 1 | 18 | Rod-to-pedal joints |
| **M8 threaded rod + clevis + pins** | 1 | 12 | Actuator shaft → pedal arm |
| **Aluminum angle / flat bar stock** | 1 | 15 | Bracket to pedal box (shared with camera-visor stock) |

---

## Rough totals

- **Front-only autonomy now (no 4 corner cams, no AGX):** ≈ **$3,500**.
- **Full 5-camera surround (no AGX):** ≈ **$3,900**.
- **With AGX Orin later:** ≈ **$5,900**.
- **To first-light RC** you only *need* (DBW is owned): spare Teensy + brake linkage + bench
  supply ≈ **$100**. Everything else is autonomy.

**Order sequence:** Livox Mid-360 first (longest lead) → mounting/enclosure/power (parallel
build) → cameras + GNSS last (plug-in once the frame and boxes are up).

## Build-order notes (physical)

1. **Frame first, on the bench.** Build the 2040 sensor bar + 2020 lidar riser + camera arms
   with drop-in T-nuts. U-bolt it to the roof struts. No drilling the cart.
2. **Vibration-isolate** the lidar and the IMU — silicone mounts, not bolted metal-to-metal.
3. **Compute box** (vented IP65, in shade/under seat) holds Jetson + hub + Teensies + bucks;
   **roofline junction box** holds the USB hub. One AOC USB3 + one Cat6 run between them.
4. **Drip loop every cable** before its gland; grease every gland; desiccant in every box.
5. **Cameras under the roof overhang** with visor hoods. Depth cam sees open air, never glass.
6. **Terminate both ends of each CAN bus** with 120 Ω. Measure pack V before the reducer.
