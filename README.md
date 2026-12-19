<h1 align="center">GEM e4 Drive-by-Wire Conversion<br>and FAU Boca Digital Twin</h1>

<p align="center">
  Machine Perception and Cognitive Robotics Lab (MPCR), Florida Atlantic University<br>
  Advisor: Dr. William Hahn
</p>

<p align="center">
  <img alt="Status: bring-up" src="https://img.shields.io/badge/status-bring--up-lightgrey">
  <img alt="ROS 2 Humble" src="https://img.shields.io/badge/ROS%202-Humble-blue">
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-orange">
  <img alt="Teensy 4.1" src="https://img.shields.io/badge/MCU-Teensy%204.1-green">
  <img alt="One camera" src="https://img.shields.io/badge/perception-one%20camera-8a2be2">
  <img alt="SIL tests" src="https://img.shields.io/badge/SIL%20tests-25%2F25%20%2B%209%2F9-brightgreen">
  <img alt="License: none yet" src="https://img.shields.io/badge/license-none%20yet-lightgrey">
</p>

<p align="center">
  <img src="media/hero_cart.jpg" width="100%" alt="Rear of the FAU MPCR Polaris GEM e4 with an 'Experimental Autonomous Vehicle' caution placard and FAU plate, Anik Sahai crouched beside it">
</p>
<p align="center"><sub>The lab's 2018 Polaris GEM e4 low-speed vehicle on the FAU Boca Raton campus.</sub></p>

<p align="center">
  <img src="media/one_camera_model_drive.gif" width="100%" alt="Simulation: the fine-tuned camera model drives the GEM e4 down a tree-lined campus sidewalk. Left: what the model sees, with its predicted path (orange) and sidewalk edges (green). Middle: top-down view. Right: live firmware, supervisor, GNSS and actuator state.">
</p>
<p align="center"><sub><b>Simulation, 3× speed.</b> One front camera → our fine-tuned comma-style model → supervisor →
the <i>real</i> Teensy firmware (compiled for the Mac) → steering and pedals. Left: what the model sees and predicts
(orange = planned path, green = sidewalk edges). The planner is never given the map or the obstacles.
<a href="media/videos/one_camera_model_full_route.mp4">Full 140 m route (mp4)</a></sub></p>

**TL;DR.** We are converting a street-legal electric golf cart into a low-speed (15 mph or less)
autonomous research vehicle for the FAU Boca campus. This repository holds the whole stack: Teensy
4.1 drive-by-wire firmware that talks to the cart's steering and brake actuators over CAN, a ROS 2
bridge that runs on a Jetson, and a Gazebo digital twin of the cart and campus that shares the same
vehicle parameters, topic names and safety state machine as the real hardware. Today, steering and
braking are under direct computer control on the bench. Self-driving uses **one front camera** and a
fine-tuned comma.ai driving model ([`Software/gem_drive`](Software/gem_drive/)). It runs end to end in
simulation against the real firmware and has not yet driven the real cart.

## What it is

The project started at MPCR around 2019, went dormant in 2020, and was revived in May 2026. The
goal is a phased path: remote drive-by-wire first, then autonomy with a safety driver in the seat,
and only much later unmanned operation. Three rules shape the design:

- **Software is never in the kill path.** A hardware E-stop loop opens a contactor that removes
  12 V from every actuator at once.
- **One source of truth for the protocol and the vehicle.** `dbw_can_protocol.h` is shared by both
  Teensy firmwares and the Python bridges; `cart_parameters.xacro` defines geometry and sensor
  poses for both the sim URDF and the real cart.
- **Sim first.** Autonomy code is written against the twin. The simulated DBW bridge runs the same
  DISENGAGED / ARMED / ACTIVE / FAULT state machine as the firmware, so the same `/dbw/cmd` topic
  drives either one.

## Demo

<table>
<tr>
<td width="50%"><img src="media/cart_runtime_dash.gif" width="100%" alt="Dash view from the cart runtime: one 1080p camera warped into the model's narrow and wide views, with the predicted path and sidewalk edges drawn on top"></td>
<td width="50%"><img src="media/soft_estop.gif" width="100%" alt="Simulation: the operator presses soft E-stop on the gamepad; the firmware goes to FAULT and the brake actuator applies"></td>
</tr>
<tr>
<td><sub><b>What the cart software sees.</b> <code>gem_drive.cart</code> warps a single 1080p camera into comma's
narrow (left) and wide (right) views; the model predicts the path (orange) and the sidewalk edges (green).
Magenta line = horizon check for camera calibration. <a href="media/videos/cart_runtime_dash.mp4">mp4</a></sub></td>
<td><sub><b>Soft E-stop from the gamepad.</b> At 2 m/s the operator presses E-STOP. The Teensies go to
FAULT within 0.1 s and the brake actuator applies (rod 0.60): stopped in 1.4 s, 1.6 m.
<a href="media/videos/soft_estop.mp4">mp4</a></sub></td>
</tr>
</table>

<p align="center">
  <a href="media/videos/whole_system_demo_phone.mp4"><img src="media/whole_system_demo_poster.jpg" width="240" alt="Poster frame of the whole-system simulation demo video (vertical, phone format)"></a><br>
  <sub><b>Whole-system demo, phone format</b> (click to play). GPS/RTK + EKF, operator gamepad, and firmware
  in the loop. This earlier cut uses the map-based expert driver, not the camera model.</sub>
</p>

### Results so far (simulation)

| What | Result |
|---|---|
| Firmware in the loop (`gemsys.selftest`): engage, steer, brake, soft + hardware E-stop, watchdogs, wheel grab | **25/25** |
| Cart runtime vs. that firmware (`gemsys.test_cart_runtime`): arm → engage → RTK lock → camera model drives → E-stop | **9/9**; steering error median 0.6°, E-stop → FAULT 0.10 s, brake 0.11 s |
| Fine-tuned (round 1) vs. stock comma model, held-out sidewalk data | path error at 2 s **0.62 m vs 1.36 m**; sidewalk-edge error **0.56 m vs 1.91 m** |
| One camera warped into both model views vs. two rendered cameras | planned path differs by 0.13 m on average |
| Closed-loop routes driven by the camera model | about **1 in 3** reach the goal. Not ready for the cart; more correction rounds next |

## System architecture

<p align="center">
  <img src="media/architecture.png" width="100%" alt="Block diagram: autonomy stack and Gazebo twin publish /dbw/cmd to a Jetson Orin NX, which talks to a Motion Teensy (EPAS18 steering over CAN 0x298) and a Pedals Teensy (Kar-Tech brake over J1939, throttle DACs, read-only GEM J1939 bus), with a hardware E-stop contactor on the 12 V actuator supply">
</p>
<p align="center"><sub>Solid blue: verified on the bench. Dashed grey: designed, not yet integrated. Drawn
with matplotlib from the design docs in <code>Hardware/</code> and <code>Software/</code>.</sub></p>

There are three physically separate CAN buses, one per fault domain:

| Bus | Rate / IDs | Who is on it | Notes |
|---|---|---|---|
| DBW | 500 kbps, 11-bit | Jetson, Motion Teensy, Pedals Teensy | Our protocol, `Software/firmware/common/include/dbw_can_protocol.h` |
| EPAS | 250 kbps, 11-bit | Motion Teensy, DCE EPAS18 Ultra ECU | Command ID `0x298` at 200 Hz; reports on `0x290`, `0x292` |
| Kar-Tech | 250 kbps, 29-bit J1939 | Pedals Teensy, brake actuator | Priority-0 command `0xFF0000`, report `0xFF0001` |
| GEM vehicle | 250 kbps, 29-bit J1939 | Pedals Teensy (listen only) | Speed (PGN 65265), gear (61445), voltage (61444); read-only through an ISO1042 |

Until the DBW bus is wired between the Jetson and the Teensies, the Jetson drives the bench
firmwares over USB serial (`Software/teleop_serial/`).

### Self-driving pipeline (`Software/gem_drive`)

```mermaid
flowchart LR
  CAM["1 camera<br/>IMX477 · 1080p · ~73°"] --> WARP["warp → comma<br/>narrow + wide views"]
  WARP --> NET["comma-style model<br/>(stock on roads,<br/>fine-tuned on sidewalks)"]
  GNSS["dual ZED-F9P RTK<br/>NMEA + UBX"] --> EKF["EKF"]
  EKF --> NAV["route + road/sidewalk<br/>handover"]
  NET --> AUT["autonomy<br/>curvature + speed"]
  NAV --> AUT
  PAD["F710 gamepad<br/>deadman · E-stop"] --> SUP["supervisor"]
  AUT --> SUP
  SUP --> DBW["JetsonDBW<br/>heartbeat · steer · throttle/brake"]
  DBW -- "DBW CAN 500 kbps" --> MOT["Motion Teensy<br/>EPAS18 steering"]
  DBW -- "DBW CAN 500 kbps" --> PED["Pedals Teensy<br/>throttle · brake · state machine"]
  EST["hardware E-stop loop<br/>(contactor)"] -. "cuts 12 V" .-> MOT
  EST -. "cuts 12 V" .-> PED
```

The planner gets only what the real cart has: camera frames, wheel speed, measured steering angle,
the EKF pose and a GPS route. `gemsys.test_boundary` fails the build if anything from the simulator
is importable by the cart runtime. Details, module table and bring-up order:
[`Software/gem_drive/README.md`](Software/gem_drive/README.md).

## Hardware

| Subsystem | Part | State |
|---|---|---|
| Vehicle | 2018 Polaris GEM e4 low-speed vehicle | On campus |
| Steering actuator | DCE Motorsport EPAS18 Ultra ECU + EPAS01 column assist (torque and angle sensors) | Installed; steered via CAN on the bench, 2026-07-10 |
| Brake actuator | Kar-Tech 1A001HAJ CAN linear actuator (closed-loop position) | Strokes and tracks commanded position on the bench, 2026-07-17; rod not yet coupled to the pedal |
| Throttle | 2x MCP4725 DAC injected into the pedal Hall pair, Omron failsafe relay | Designed; pedal Hall pair still to be characterized |
| Microcontrollers | 2x Teensy 4.1 (FlexCAN_T4), "Motion" and "Pedals" | Bench firmware running |
| Compute | Jetson Orin NX (Ubuntu 22.04, ROS 2 Humble); Jetson AGX Orin planned for perception | Orin NX running `gem_dbw_bridge` |
| Sensors | Livox Mid-360 LiDAR, ZED 2i + ZED Mini + 5 GMSL cameras, dual u-blox ZED-F9P RTK, VectorNav VN-100 | Selected and modelled in the twin; not mounted on the cart |
| Safety | Hardware E-stop loop, Kilovac LEV200 contactor | Designed |

Wiring, plug layouts and the bill of materials are in [`Hardware/`](Hardware/), starting with
[`WIRING_DIAGRAM.md`](Hardware/WIRING_DIAGRAM.md) and [`system_design.md`](Hardware/system_design.md).

<p align="center">
  <img src="media/hydraulic_brake_diagram_2019.png" width="49%" alt="2019 hydraulic brake system diagram: existing master cylinder plus a second master cylinder driven by a CAN linear actuator, joined to the front and rear lines through shuttle valves">
  <img src="media/brake_line_schematic.png" width="49%" alt="Brake line schematic with hose lengths, banjo and AN fittings, shuttle valves and two master cylinders">
</p>
<p align="center"><sub>Left: hydraulic brake system diagram from the first phase of the project (MPCR, drawn by
Louis-Christophe Fortier, 2019): a second, actuator-driven master cylinder joins the stock lines
through shuttle valves, so either the pedal or the computer can brake. Right: the matching brake-line
schematic with hose lengths and fittings. The 2026 bring-up drives a Kar-Tech CAN linear actuator.</sub></p>

### Firmware

All firmware is PlatformIO for Teensy 4.1, under [`Software/firmware/`](Software/firmware/):

| Project | Purpose |
|---|---|
| `steer_test_teensy` (+ `drive.py`) | Bench steering: sends EPAS `0x298` frames from single-key serial commands |
| `brake_test_teensy` (+ `brake.py`) | Bench braking: Kar-Tech J1939 extend, retract, engage, release |
| `brake_sniff_teensy` | Listen-only dump of every ID on the brake bus |
| `motion_teensy` | Integration firmware: DBW bus to EPAS bridge, manual-override detection (in progress) |
| `pedals_teensy` | Integration firmware: throttle DACs, brake, state machine, J1939 sniffer (in progress) |
| `pedal_sim_keys` | Keyboard/button throttle-pedal simulator for bench work |
| `kartech_brake_reference` | Recovered 2020 Arduino J1939 brake code, kept for reference |

## Software stack

| Package | Where it runs | What it does |
|---|---|---|
| [`gem_drive`](Software/gem_drive/) | Jetson | **ROS-free cart runtime**: one camera → model → supervisor → DBW CAN; GNSS/EKF, calibration, route builder, Teensy flasher |
| [`gem_dbw_bridge`](Software/autonomy_ws/src/gem_dbw_bridge/) | Jetson | `/dbw/cmd` to SocketCAN `can0`, `JETSON_HEARTBEAT` (`0x100`) at 50 Hz, publishes `/vehicle/*` |
| [`gem_teleop`](Software/autonomy_ws/src/gem_teleop/) | Jetson or dev box | Gamepad `/joy` to `/dbw/cmd` |
| [`teleop_serial`](Software/teleop_serial/) | Jetson | Logitech F710 straight to the bench Teensies over USB serial, with a calibration wizard |
| [`sim_dbw_bridge`](Sim/Cartagena_GEM_E4_workspace/ros2_ws/src/sim_dbw_bridge/) | Sim | Same state machine and safety gates as the firmware, emits `/cmd_vel` to Gazebo |
| [`pure_pursuit`](Sim/Cartagena_GEM_E4_workspace/ros2_ws/src/pure_pursuit/) | Sim | Waypoint follower on the breezeway world |

How a ROS Ackermann command becomes wheel motion is written up in
[`Software/dbw_translation_architecture.md`](Software/dbw_translation_architecture.md).

## Simulation twin

**Sidewalk + whole-system sim (Mac-native)**, [`Sim/sidewalk_sim/`](Sim/sidewalk_sim/): MetaUrban campus
sidewalks with pedestrians. The *real* Motion and Pedals firmware is compiled for the host and wired to
simulated EPAS18, Kar-Tech, GEM-controller and E-stop models. On top run simulated F9P GPS and the
operator gamepad, plus the same `gem_drive` modules the Jetson runs. This is where the camera model is
trained and scored.

**Gazebo twin (Linux)**:

The twin lives in [`Sim/`](Sim/). It is built on Gazebo Harmonic and ROS 2 Humble, starting from
the Cartagena GEM e4 workspace and the UIUC `gem_ws` / GEM-Illinois simulator. The `gem_sim` package adds
the full-sensor URDF (7 cameras, LiDAR, two GNSS antennas, IMU) and the launch files. Campus worlds
are generated from OpenStreetMap and Google Photorealistic 3D Tiles by the pipeline in
`ros2_ws/tools/` (fetch OSM, download tiles, import, crop, merge, re-anchor, write SDF).

| Tier | Region | State |
|---|---|---|
| T1 | Breezeway, Engineering East to Wimberly Library | Built (`pure_pursuit/worlds/fau_breezeway.sdf`) |
| T2 | Academic core | Not started |
| T3 | Full Boca campus | Not started |

<p align="center">
  <img src="media/openpilot_sim_frame.png" width="70%" alt="Forward camera frame from a MetaDrive simulation of the GEM e4 on a multi-lane road">
</p>
<p align="center"><sub>Forward camera frame from <code>Sim/openpilot_sim/gem_env/drive_gem.py</code>: a GEM e4 vehicle
configuration driving in MetaDrive under MetaDrive's built-in autopilot (not openpilot's model). This is
a side experiment for running openpilot models against the cart. No Gazebo screenshot is committed yet.</sub></p>

## Method

The method is interactive imitation learning on a pretrained driving model. The full write-up is in
[`Sim/sidewalk_sim/README.md`](Sim/sidewalk_sim/README.md#method-and-references).

1. **Start from comma's openpilot driving model** (architecture and weights) [1, 2].
2. **Noise-injected expert data in simulation**, so the data includes recoveries (DART [3]).
3. **DAgger rounds**: the model drives, the expert labels the states it actually visits [4].
4. **On the cart, human-gated corrections**: only the safety driver's takeovers become labels
   (HG-DAgger [5]). The plan is to move to Stanford's **Live Imitation** [6]: learn while the operator
   intervenes, with no separate rounds.

<sub>[1] comma.ai, openpilot 1.0 model card, 2025 · [2] Goff et al., *Learning to Drive from a World Model*,
arXiv:2504.19077 · [3] Laskey et al., *DART*, CoRL 2017 · [4] Ross, Gordon, Bagnell, *DAgger*, AISTATS 2011 ·
[5] Kelly et al., *HG-DAgger*, ICRA 2019 · [6] Muppidi, Ankile, Yao, Sridhar, Kim, Finn, *Live Imitation: Robot
Learning in Minutes*, [arXiv:2612.16126](https://arxiv.org/abs/2612.16126), 2026.</sub>

## Status

Hardware rows last checked against [`docs/internal/STATUS.md`](docs/internal/STATUS.md) (2026-07-17); software rows 2026-12-19.

| Track | State |
|---|---|
| Steering under direct computer control | Done on the bench with `steer_test_teensy`: EPAS18 steered over CAN (`0x298`, 250 kbps). The main `motion_teensy` firmware does not steer yet |
| Braking under direct computer control | Done on the bench with `brake_test_teensy`: Kar-Tech actuator tracks commands. `pedals_teensy` still uses the old brake frame; pedal linkage still mechanical work |
| Gamepad drive (Jetson to Teensies over USB serial) | Working on the bench |
| Jetson `gem_dbw_bridge` | Implemented and smoke-tested (opens `can0`, heartbeat byte-exact in loopback) |
| ROS to Teensy integration over the DBW CAN bus | Planned, not started ([plan](Software/ROS_INTEGRATION_PLAN.md)) |
| Throttle by wire | Designed, not built |
| Sensors on the cart | Not mounted; modelled in sim only |
| Integration firmware (`motion_teensy`, `pedals_teensy`) | Brake command ID fixed to the bench-proven `0xFF0000`, steering in decidegrees, fail-to-applied FAULT. Passes 25/25 in SIL and compiles; **not yet flashed** |
| One-camera self-driving (`gem_drive`) | End to end in simulation (9/9) against the real firmware; camera model finishes about 1 in 3 routes. Next: shadow mode on the cart |
| Perception, localization, planning | Sim only |
| Campus worlds | T1 built; T2 and T3 not started |
| Driving metrics | None yet: the cart has not driven itself |
| FAU Risk Management approval for on-campus driving | Not started |

## How to run

**Simulation (Ubuntu 22.04).** macOS cannot run Gazebo Harmonic reliably; use Linux.

```bash
git clone https://github.com/AnikS22/golf-cart-code.git ~/golf-cart-code
cd ~/golf-cart-code
bin/setup_linux.sh           # ROS 2 Humble + Gazebo Harmonic + deps + colcon build
bin/setup_linux.sh launch    # Gazebo with the FAU breezeway world, the cart and its sensors

# in another terminal: drive it with a gamepad through the simulated DBW bridge
ros2 run joy joy_node
ros2 run gem_teleop joy_to_ackermann_node
```

On a Mac, `bin/preview_urdf.sh` produces a flat URDF you can inspect in Foxglove. Full notes:
[`docs/internal/LINUX_QUICKSTART.md`](docs/internal/LINUX_QUICKSTART.md).

**Rebuilding a campus world** needs a Google Maps Platform key with the Map Tiles API enabled. The
key is read from the environment and is never stored in the repo:

```bash
export GOOGLE_MAPS_API_KEY=...   # your own key
Sim/Cartagena_GEM_E4_workspace/ros2_ws/tools/build_world.sh <region>
```

**Sidewalk sim + firmware-in-the-loop (macOS or Linux).**

```bash
cd Sim/sidewalk_sim && bash setup.sh
.venv/bin/python -m gemsys.selftest              # 25 firmware checks, ~5 s
.venv/bin/python -m gemsys.test_cart_runtime     # cart runtime vs. SIL firmware
.venv/bin/python -m gemsys.run_system --driver model --one-camera --camera --video
```

**Plug in both Teensies (identify, flash, bench-check).**

```bash
pip install -e "Software/gem_drive[cart]" platformio
python -m gem_drive.teensy register              # once: plug in Motion, then Pedals
python -m gem_drive.teensy bringup --can can0    # waits for both → build → flash each → check
```

**One-camera cart runtime (Jetson).** Shadow mode first: the model runs live while a person drives,
and nothing is sent on CAN.

```bash
python -m gem_drive.cart --shadow --mission route.json --camera-calib cam.json \
    --weights sidewalk_r2.onnx --camera /dev/video0 --gnss /dev/ttyACM0 --can can0
```

**Bench firmware (Teensy 4.1).**

```bash
cd Software/firmware/steer_test_teensy && pio run -t upload && python3 drive.py
cd Software/firmware/brake_test_teensy && pio run -t upload && python3 brake.py
```

**Jetson runtime.**

```bash
bin/setup_can_bus.sh                          # bring up can0 at 500 kbps
ros2 launch gem_teleop teleop.launch.py       # gamepad -> /dbw/cmd -> gem_dbw_bridge
python3 Software/teleop_serial/gem_gamepad.py # or: gamepad straight to the bench Teensies
```

Only run anything that moves the real cart with the wheels off the ground or a safety driver in the
seat, and with the E-stop in reach.

## Repository layout

```
Hardware/        component selection, wiring diagrams, plug layouts, BOM, Jetson systemd units
Software/
  firmware/      Teensy 4.1 PlatformIO projects + shared CAN protocol header
  gem_drive/     ROS-free cart runtime: one camera → model → supervisor → DBW CAN
  autonomy_ws/   ROS 2 workspace for the Jetson (gem_dbw_bridge, gem_teleop)
  teleop_serial/ USB-serial gamepad driver for the bench firmware
Sim/
  Cartagena_GEM_E4_workspace/  Gazebo twin: gem_sim, sim_dbw_bridge, pure_pursuit, world tools
  sidewalk_sim/                MetaUrban sidewalk sim + firmware-in-the-loop whole-system sim
  openpilot_sim/               MetaDrive / openpilot experiments and HPC provisioning
  macos/, preview/             macOS container and URDF preview helpers
Old_code/        2019-2020 steering and brake code, kept for reference
bin/             setup, CAN, sim and sync scripts
docs/internal/   lab working notes: master plan, status log, primer, quickstart, resume guide
media/           images, GIFs and videos used in this README
```

## Team and credits

- **FAU Machine Perception and Cognitive Robotics Lab (MPCR)**, advisor **Dr. William Hahn**.
- **Contributors to this repository:** Anik Sahai, Angel Mercedes, and another lab contributor.
- **2019-2020 team:** the original MPCR golf cart group, whose steering and brake code is kept in
  `Old_code/` and whose brake diagrams appear above (Louis-Christophe Fortier).
- **Simulation base:** the Cartagena GEM e4 Gazebo workspace, the UIUC Robotics
  [`gem_ws`](https://github.com/UIUC-Robotics/gem_ws) and GEM-Illinois
  [`gem-simulator`](https://github.com/GEM-Illinois/gem-simulator).

## License

No license has been chosen yet; the lab will decide. Until then, all rights are reserved by the
authors. Please ask before reusing the code.
