# Sidewalk sim — GEM E4 on cart-legal campus paths (Mac-native)

Procedurally generated sidewalks, crosswalks, street furniture and pedestrians
([MetaUrban](https://github.com/metadriverse/metaurban), ICLR 2025, built on MetaDrive),
with the GEM E4 as the ego vehicle. It runs natively on the M5 Max: no CARLA,
no NVIDIA, no VM.

It does two jobs:

1. **Closed-loop test bench.** Does a driver (the expert now, our camera model later)
   keep the cart on paths a golf cart may use, clear of objects and people?
2. **Training-data generator.** Writes narrow and wide dashcam video with
   openpilot-format future-trajectory labels (see "Path to a comma-style model").

Sibling of `../openpilot_sim/` (Comma's road model in MetaDrive on roads) and
`../Cartagena_GEM_E4_workspace/` (Gazebo digital twin of FAU, Linux).

## Quick start

```bash
cd Sim/sidewalk_sim
bash setup.sh                                          # ~5 min; tiny assets, no form
.venv/bin/python -m gemsw.run --episodes 3 --video     # → out/ep_000.mp4 (dashcam | top-down)
.venv/bin/python -m gemsw.run --episodes 50 --save-data  # → data/ep_XXXXX/{narrow,wide}.mp4, labels.npz
.venv/bin/python -m gemsw.run --episodes 20 --map 3    # random 3-block maps instead of one intersection
```

Every run prints one JSON line per episode plus a `SUMMARY`, and writes
`out/results.json`. Options: `--vmax` (m/s, default 5 mph), `--wanderers`,
`--crossers`, `--object-density`, `--min-route`, `--window` (live 3-D view).

## Whole-system sim (`gemsys/`): world + GPS + real Teensy firmware + operator controller

```bash
.venv/bin/python -m gemsys.selftest                       # firmware-in-the-loop checks, ~5 s
.venv/bin/python -m gemsys.run_system --list              # environments + scenarios
.venv/bin/python -m gemsys.run_system --env narrow_trees --scenario nominal --video
.venv/bin/python -m gemsys.run_system --env campus_core --scenario soft_estop --video
.venv/bin/python -m gemsys.run_system --suite             # every env + every safety scenario
.venv/bin/python -m gemsys.run_system --live              # YOU are the operator (pad or keys)
```

`--camera` adds the front wide (110°) dashcam with an overlay (`overlay.py`): green =
cart-legal and wide enough, yellow = legal but too narrow, red = not for the cart,
orange band = planned path (cart width, 5 m ticks), white arc = where the current
steering angle goes, cyan boxes = pedestrians, magenta bar = planner stopping. It is
drawn from the map + plan, **not** from perception, and is not occluded by objects.
`--no-overlay` gives the raw image.

Output: `out/system/<time>/<run>/` with `result.json`, `log.npz` (truth vs estimate,
commands vs actuator, states), `mission.json` (the GPS waypoints), both Teensy
consoles (`motion_console.log`, `pedals_console.log`) and `ep.mp4` (top-down with
GNSS fixes coloured by fix type + tree-canopy shading | system HUD).

What runs each step (dt 40 ms world, 5 ms hardware):

| Layer | Module | Real-cart counterpart |
|---|---|---|
| GNSS: dual ZED-F9P, NMEA GGA/RMC/GST + UBX-NAV-RELPOSNED, fix type driven by tree/building canopy from the map + NTRIP state | `gnss.py` | 2× simpleRTK2B, 1.0 m baseline |
| IMU yaw rate (bias + noise), J1939 wheel speed via Pedals | `gnss.py`, `hardware.py` | BNO086 / VN-100, GEM VCU |
| EKF (parses the real message formats; lever arm, latency, gating) | `localization.py` | runs on the Orin NX as-is |
| **Camera-only driving**: narrow + wide front frames → comma's network (stock on road, fine-tuned on sidewalk) → plan → curvature + speed; GPS route gives only the turn intent + surface tag | `autonomy.py`, `policy.py`, `comma_torch.py`, `nav.py` | autonomy stack (Orin) |
| Supervisor: operator > safety gates > autonomy; localization gate | `supervisor.py` | Jetson |
| Jetson DBW node: heartbeat with request byte, 50 Hz cmds, speed controller | `jetson.py` | port into `gem_dbw_bridge` |
| **Motion + Pedals Teensy firmware — the actual `main.cpp` files** | `sil/`, `teensy_sil.py` | the two Teensy 4.1s |
| EPAS18 ECU, Kar-Tech actuator, throttle DAC/relay/plausibility, GEM VCU J1939, E-stop loop → Kilovac → 12 V rail | `plant.py`, `hardware.py` | the cart |

**The operator controller is the master.** `--live` uses any SDL gamepad (F710: D mode
on macOS) or the keyboard:

| Pad | Keys | Action |
|---|---|---|
| RB (hold) | SPACE (toggle) | deadman: autonomy moves only while held |
| BACK | ESC | soft e-stop (latched): FAULT on both Teensies → brake applied |
| Y | K | wireless HW e-stop: opens the series loop → Kilovac drops 12 V |
| A / X / B | A / E / D | arm / engage / disengage |
| START | C | clear e-stop (cart stopped) = key cycle |
| sticks/triggers | arrows | takeover → teleop through the same DBW path |

Losing the pad link for 0.5 s is a soft e-stop. The soft e-stop is software (DBW
bus); the hardware loop stays the only true kill path, as the cart design requires.

Environments (`environments.py`): `campus_core`, `narrow_trees`, `commercial_busy`,
`residential`, `t_junction`, `roundabout`, `long_route`, and GNSS stress tests
`gps_outage`, `no_ntrip`, `no_rtk`. Scenarios (`scenarios.py`): `nominal`,
`soft_estop`, `hw_estop`, `hw_estop_phase4`, `link_loss`, `deadman`, `takeover`,
`jetson_crash`, `motion_hang`, `wheel_grab`, `brake_pedal`.

Suite results (2026-12-17, one seed each, `--suite`):

| Run | Result |
|---|---|
| 7 environments, nominal | 7/7 arrived · 0 at-fault ped hits · 0 % off cart-legal surface · worst cross-track 0.61 m · min object clearance 0.22 m · loc error while moving ≤ 9 cm |
| soft e-stop / link loss / Jetson crash | FAULT + brake 600‰ · stopped in 1.5–2.0 s, 2.1–3.0 m from ~2.2 m/s |
| wheel grab | DRIVER_OVERRIDE → system FAULT · 1.7 s, 2.4 m |
| brake pedal | DISENGAGED (driver has it) · 1.3 s |
| HW e-stop, Phase-1 cart | 12 V gone → no brake actuator → **coasts** 3.8 s / 4.2 m (sim rolling drag; real coast-down unmeasured) |
| HW e-stop + Phase-4 fail-engage brake | 0.8 s / 0.6 m |
| deadman, takeover | stop/teleop then resume → arrived |
| GNSS outage 20 s / NTRIP lost 60 s | arrived (slows on DEGRADED, holds on LOST); loc error ≤ 23 cm |
| no RTK at all | **refuses to drive** (holds 90 % of the time): plain GNSS is 1–3 m, wider than the sidewalk margin |

Model values that are estimates, not measurements (calibrate on the cart): EPAS
column slew/deadband response and the 3.6°/bit angle scale, Kar-Tech
`POS_RELEASE/POS_FULL` (linkage not fitted), GEM traction response to pedal,
brake decel per rod travel, GNSS canopy attenuation.

**Map fix (2026-12-17):** MetaUrban gives every object a collision box equal to its
model's overall bounding box. For trees that box is centred on the canopy, and the
rendered trunk stands 1.55 m outside it on average (max 3.1 m; 73 % of trees off by
> 0.3 m). Physics doesn't collide with the trunk. `CartMap` now also blocks the convex hull
of each model's rendered geometry below cart height (`visual_footprint`). Every
result recorded before this fix planned against the boxes only, so it could pass
through trunks without registering a crash.

The results table above was recorded with `--driver teacher`, the privileged
ground-truth expert. That driver is kept only to compare against and to make labels.

## Camera model: comma on roads, fine-tuned comma on sidewalks

**The driving stack never sees the simulator's map, objects or pedestrians.**
`gemsys/autonomy.py` gets only what the cart has: the front camera frames, wheel
speed, the measured steering angle, the EKF pose, and the GPS route (waypoints tagged
`sidewalk`/`road`). `python -m gemsys.test_boundary` walks its imports and fails if
any ground-truth module (`gemsys/privileged/`, `gemsw/cart_map`, `gemsw/peds`, MetaUrban) is
reachable. Ground truth is used for exactly two things: training labels (`privileged/teacher.py`)
and scoring runs.

- **Same network, two weight sets.** Road segments use comma's stock `driving_supercombo.onnx`.
  Sidewalk segments use our fine-tuned copy. Both run side by side so the incoming one is warm
  at a handover (2 s hysteresis, slow to the sidewalk limit first).
- **comma's own frames and timing** (`camrig.py`, `policy.py`): narrow f = 910 px / wide f = 455 px,
  512×256, horizon rows 47.6 / 151.8, two frames 0.2 s apart, 5 Hz hidden-state context, rising-edge
  desire. Curvature/accel come from the plan as in openpilot's `drive_helpers.py` (curvature + = right).
  On curved sim roads, stock comma's predicted curvature has the right sign and size.
- **The network converts to PyTorch and trains on the Mac** (`comma_torch.py`): onnx2torch with
  shims for opset 20, batch-agnostic reshapes, verified against onnxruntime (corr 1.0000).
- **Labels** (`privileged/teacher.py`): from the cart's *current* state, the expert is rolled forward
  10 s. The result is written into comma's own heads: `plan` = what to do, `road_edges` = the
  sidewalk's edges, `lead` = the nearest pedestrian in the corridor.
- **Data** (`datagen.py`): round 0 = the teacher drives with steering noise (DART) so the data
  contains recoveries. Rounds 1+ = DAgger: the model drives, the teacher labels its states and takes
  over (counted) if it strays.
- **Training** (`finetune.py`, MPS or CUDA): Laplace NLL on plan/edges/lead, BCE on lead_prob, and
  the hidden-state history recomputed every epoch.

```bash
.venv/bin/python -m gemsys.datagen --episodes 60 --driver teacher --out data/gemsys/r0
.venv/bin/python -m gemsys.finetune --data data/gemsys/r0 --out models/sidewalk_r1.pt
.venv/bin/python -m gemsys.datagen --episodes 40 --driver student --weights models/sidewalk_r1.pt --out data/gemsys/r1
.venv/bin/python -m gemsys.finetune --data data/gemsys/r0,data/gemsys/r1 --init models/sidewalk_r1.pt --out models/sidewalk_r2.pt
.venv/bin/python -m gemsys.run_system --driver model --video        # newest models/sidewalk_*.pt drives
```

### Method and references

Training is interactive imitation learning on top of a pretrained driving model:

1. **Initialisation.** comma's openpilot driving model (supercombo; model card [1], world-model
   training [2]) supplies the architecture and initial weights.
2. **Round 0, off-policy with noise injection.** A privileged expert drives with injected steering
   noise, so the data contains recovery states (DART [3]).
3. **Rounds 1+, on-policy aggregation.** The learner drives; the expert labels the states the learner
   visits; datasets are aggregated and the model is retrained (DAgger [4]). In simulation the expert
   is the ground-truth planner, so it labels every state.
4. **On the cart, human-gated corrections (planned).** No expert labels every state on the real
   cart. The safety driver takes over only when needed, and only those takeover segments are used as
   labels (HG-DAgger [5]). Live Imitation [6] (Stanford, 2026) is the next step and the method we
   plan to adopt. It keeps the human-gated labels: imitation uses only the operator-controlled steps
   (`h_t = 1`) from episodes the operator marks successful. It also removes the rounds: a learner
   takes gradient steps on the growing buffer while collection continues, and the robot queries the
   newest weights at every policy call. The authors report 88–100 % success on 7 of 9 bimanual
   manipulation tasks within 17–40 min from power-on.
   The cart already provides what this needs:
   - The gamepad deadman/takeover in `gem_drive/supervisor.py` is the intervention signal `h_t`.
   - The `ENGAGE`/`DISENGAGE` buttons bound the episodes.
   - `log.jsonl` + `dash.mp4` record the observations.

   Still to add:
   - A success/failure button.
   - Logging the operator's steering and speed while `h_t = 1`.
   - The concurrent learner, with an off-cart GPU sending weights to the Jetson.

   Two differences from [6]. We fine-tune a pretrained model rather than train from random weights.
   And the "robot" here is a 600 kg vehicle, so on-cart updates run only in the low-speed
   safety-driver phase, behind the hardware E-stop.

[1] comma.ai, "openpilot 1.0 model card", 2025. https://blog.comma.ai/1.0release-model-card/
[2] Goff et al., "Learning to Drive from a World Model", arXiv:2504.19077, 2025.
[3] M. Laskey, J. Lee, R. Fox, A. Dragan, K. Goldberg, "DART: Noise Injection for Robust Imitation
    Learning", CoRL 2017. arXiv:1703.09327.
[4] S. Ross, G. Gordon, J. A. Bagnell, "A Reduction of Imitation Learning and Structured Prediction to
    No-Regret Online Learning", AISTATS 2011. arXiv:1011.0686.
[5] M. Kelly, C. Sidrane, K. Driggs-Campbell, M. J. Kochenderfer, "HG-DAgger: Interactive Imitation
    Learning with Human Experts", ICRA 2019. arXiv:1810.02890.
[6] A. Muppidi, L. Ankile, J. H. Yao, A. Sridhar, B. Kim, C. Finn, "Live Imitation: Robot Learning in
    Minutes", arXiv:2612.16126, Dec 2026 (preprint, Stanford). https://arxiv.org/abs/2612.16126 ·
    project page https://aneeshers.github.io/live-imitation/ (the HTML version lists the fifth author
    as "Ji Woong Kim"; check against the PDF before publishing).

Known gaps: both comma frames first see the ground 6.5 m ahead (camera 1.5 m, level horizon), so the
near field needs the lidar/bumper layer. Pedestrians are grey box proxies in MetaUrban's tiny asset
pack (a domain gap to real people). No road segments in the sim missions yet, so the road↔sidewalk
handover is untested in closed loop.

## What "where a golf cart can go" means here (`gemsw/cart_map.py`)

| Surface | Cart may drive? | How it is encoded |
|---|---|---|
| Clear sidewalk zone (`sidewalks`) | yes | rasterised at 0.1 m |
| Crosswalks | yes | rasterised; curb ramps added across the roadside strip |
| Road lanes | **no** | never rasterised |
| Furnishing strip (trees, poles, benches), grass buffer, lawns, building frontage | **no** | not legal, except the ramp strip at each crosswalk |
| Static objects anywhere (benches, bins, hydrants, poles, signals…) | **no** | footprint stamped out of the legal mask |
| Corridors narrower than cart width + 2×margin + 0.5 m (≈2.5 m) | **no** | `too_narrow`; leaves room to pass a pedestrian |
| Curbs (0.15 m slab edge between sidewalk and crosswalk/road) | only crossed **within 35° of perpendicular** | raycast height map → curb mask + normal |

**Planner.** Forward-only Hybrid A* (Dolgov et al. 2008) over the rear-axle pose.
- Motion primitives use the real GEM bicycle model: 1.83 m wheelbase, ±28° steer, planned at 90% of lock so the tracker keeps authority. The minimum turning radius is 3.4 m.
- Collision checks use a 5-circle footprint of the 3.05 × 1.40 m body plus a 0.30 m margin.
- The cost term favors the centre of the path and penalises steering changes.

**Expert driver** (`gemsw/controller.py`):
- *Steering:* rear-axle feedback law (Paden et al. 2016). It feeds forward the planned curvature and does not cut corners; pure pursuit cut corners and clipped a traffic-signal pole in testing.
- *Speed:* 5 mph Phase-1 governor, 0.8 m/s² lateral-accel curve limit, smooth stop at the goal.
- *Pedestrians:* each person's motion is predicted 4 s ahead at constant velocity. If anyone enters the cart's swept corridor (cart width + 1.2 m per side), the cart brakes at 2 m/s² to stop 2 m short.

**Vehicle** (`gemsw/cart.py`). All values come from `Hardware/cart_parameters.md` / `cart_parameters.xacro`:
- Body: 3.05 × 1.40 × 2.00 m, 709 kg, track 1.27 m.
- Cameras at the windshield mount (+0.45 m, 1.50 m high):
  - **narrow** = Leopard IMX390, 60°
  - **wide** = ZED 2i, 110°
- Bullet raycast-vehicle tuning, calibrated by measurement:

| Quantity | Target | Setting | Measured |
|---|---|---|---|
| Acceleration | GEM ≈ 1.6 m/s² | engine force 285 | 1.35 m/s² net of rolling drag |
| Full braking | ≈ 3.0 m/s² | brake 10.7 | 2.9 m/s² |

Bullet's brake is only linear below about 15 (≈0.28 m/s² per unit); above that the wheels lock and the result becomes non-physical.

## Metrics (per episode)

| Field | Meaning |
|---|---|
| `status` | `arrived` / `crash_static` / `timeout` / `no_route` |
| `off_path_frac` | fraction of steps where the cart's true rectangle left the legal surface |
| `xte_mean_m`, `xte_max_m` | rear-axle cross-track error vs. the plan |
| `min_clear_static_m` | worst footprint clearance to any non-legal cell/object (negative = overlap) |
| `ped_collisions` | **at-fault** contacts: cart moving > 0.3 m/s and the person ahead of the cart's centre |
| `ped_contacts_cart_stopped_or_from_behind` | stand-in pedestrians never yield, so they can walk into a stopped cart. Counted separately |
| `yield_frac` | fraction of time the cart was slowing or stopped for a person |

## Baseline results (expert driver, 2026-12-16)

35 episodes; 12 wanderers and 4 dart-out crossers each; 5 mph governor; routes 50–200 m.
- `--seed 100 --episodes 20`: 4-way intersection blocks
- `--seed 200 --episodes 15 --map 3`: random 3-block maps

All 7 MetaUrban sidewalk styles appeared.

| Metric | Result |
|---|---|
| Arrived | **35 / 35** |
| At-fault pedestrian collisions | **0** |
| Static-object crashes | **0** |
| Time with footprint off cart-legal surface | **0 %** |
| Cross-track error | mean 4–7 cm, worst 0.58 m |
| Min clearance to any object / illegal surface | ≥ 0.14 m (beyond the 0.30 m planning margin, which tracking error used up) |
| Not-at-fault contacts (cart stopped or ≤ 0.3 m/s, or person behind its centre) | 24, in 35 episodes; stand-ins never step aside |

The last row is a measurement gap, not a pass. The 0.3 m/s threshold means a cart creeping into someone counts as not-at-fault. Tighten it to 0.1 m/s once pedestrians can yield.

Bugs this bench caught along the way, now fixed:
- **Pure pursuit cut a corner into a traffic-signal pole.** Fixed by switching to rear-axle feedback steering.
- **The cart railed along a curb edge** after starting parallel to it. Fixed with the curb-crossing rule.
- **MetaUrban's default actuators** gave 3.7 m/s² acceleration and 16 m/s² braking. Fixed by calibration.

## Known limits (read before trusting a number)

- **Tiny asset pack.**
  - Pedestrians are coloured boxes with the right collision size, and two sidewalk textures are stand-ins.
  - To get MetaUrban's animated humans, wheelchairs and full textures, fill out the [license form](https://forms.office.com/r/tFBRFk7u4E) and then run `bash setup.sh --full`.
  - MetaUrban's own pedestrian manager (`SidewalkDynamicMetaUrbanEnv`) crashes without those assets, which is why `gemsw/peds.py` exists.
- **Stand-in pedestrians are adversarial**: they never yield or step aside. "Wanderers" walk A→B on the legal surface; "crossers" step across the route when the cart is 8–12 m away.
- **Generic city blocks, not FAU.** The geometry comes from MetaUrban's procedural generator. For FAU's actual paths, use the OSM world in `../Cartagena_GEM_E4_workspace` (Gazebo, Linux), or feed FAU path polygons into `CartMap` (it only needs polygons).
- **The cart's steering is instantaneous.** The real EPAS18 column has 50–200 ms of lag. Add a first-order lag before trusting closed-loop results with a learned model.
- **Bullet's raycast wheels rail along curb edges** if the cart drives parallel to one. The curb-crossing rule in the planner exists because of this, and it matches how a careful driver behaves.

## Path to a comma-style model

Summary of how comma trained openpilot 1.0 (model card: https://blog.comma.ai/1.0release-model-card/,
world-model paper: https://arxiv.org/abs/2504.19077) and how this sim slots in:

| comma | us |
|---|---|
| Narrow + wide cameras warped to a fixed virtual camera, 2 frames × 6 YUV channels at 128×256 | `narrow.mp4` (60°) + `wide.mp4` (110°), 512×256, same mount |
| Labels = logged future ego pose (Kalman-fused GNSS/IMU/vision), 33 points at `T_IDXS = 10·(i/32)²` s, no human labelling | `labels.npz: plan_target[t, 33, (x, y, yaw)]` in the cart frame at the same `T_IDXS` (sim ground truth now; RTK + VN-100 on the real cart) |
| Encoder (FastViT-T12 "Scarab" / ConvNeXt "Springbok") → causal transformer over 2 s → plan head, Laplace NLL loss | same shape, small encoder; our data is ~10³–10⁴× smaller |
| **On-policy training** in a learned world-model simulator. Pure behaviour cloning had the best open-loop error but failed most closed-loop tests | Pretrain BC on sim + real logs, then **close the loop here**: the model drives, the expert (ground-truth planner) supplies the corrective label on the model's own states (DAgger-style) |
| Model weights: MIT, ONNX in the openpilot repo. Training code: not public | Use comma weights only as an init/teacher (onnx2torch). Road → sidewalk is a large domain gap |

Open on our side, in order:
1. A small PyTorch policy plus a `--policy` hook in `gemsw.run`, so the model drives and is scored by the same metrics.
2. DAgger loop.
3. Real-cart log ingestion (RTK/IMU → `plan_target`) using the same `labels.npz` schema.

## Files

```
setup.sh            reproducible env (uv, Python 3.10, MetaUrban @ 6b8ff9a, ORCA build, assets)
gemsw/cart.py       GEM spec + MetaUrban ego registration + sim actuator calibration
gemsw/cart_map.py   cart-legal raster, curb detection, Hybrid A*, path densify
gemsw/controller.py expert: rear-axle feedback steering, speed profile, pedestrian yield
gemsw/peds.py       stand-in pedestrians (wanderers + dart-out crossers), rendered as boxes
gemsw/run.py        episode runner: metrics, video, dataset writer
gemsw/base_config.py MetaUrban config keys its own defaults omit
```
