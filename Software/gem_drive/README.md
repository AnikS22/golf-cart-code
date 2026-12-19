# gem_drive — the cart's driving software (Jetson)

One front camera + the GPS route → comma's driving network (stock on roads, our
fine-tuned copy on sidewalks) → supervisor → drive-by-wire CAN → the two Teensies.

```
GNSS (2× ZED-F9P, serial) ─► EKF ─► pose + health ─────┐
USB camera ─► OneCamera warp ─► camera model(s) ───────┼─► Autonomy ─► steer + speed
F710 pad (/dev/input/js0) ─► OperatorInput ────────────┴─► Supervisor ─► request + command
                                                            JetsonDBW ─► can0 ─► Motion + Pedals Teensy
```

**The sim runs these same files.** `Sim/sidewalk_sim/gemsys/{dbw,jetson,localization,nav,policy,
autonomy,supervisor,viz}.py` are aliases of the modules here, so everything the sim tests
against the real firmware (SIL) is what runs on the Jetson.

| Module | What |
|---|---|
| `cart.py` | the runtime (`python -m gem_drive.cart`): 100 Hz loop, logging, dash video |
| `protocol.py` | DBW CAN protocol, parsed from `Software/firmware/common/include/dbw_can_protocol.h` at import |
| `dbw.py` | heartbeat + request byte (engage / disengage / soft e-stop), command frames, speed PI + brake |
| `supervisor.py` | operator > e-stop > deadman > localization gate > autonomy |
| `teensy.py` | Plug in both Teensies: find, identify (USB serial / console), flash, bench-check (USB + CAN) |
| `gamepad.py` | F710 reader; uses `teleop_serial/gem_gamepad_map.json` if calibrated |
| `camera.py` | one physical camera → comma's narrow + wide model frames (exact remap through the lens model) |
| `policy.py`, `autonomy.py`, `nav.py` | camera model (ONNX on the cart), road/sidewalk mode switch, turn intent from the route |
| `gnss.py`, `localization.py` | NMEA/UBX parsing, stream splitter, EKF + OK/DEGRADED/LOST health |
| `hwio.py` | SocketCAN, V4L2 camera, u-blox serial + NTRIP client |
| `calibrate.py`, `mission.py`, `export_onnx.py` | camera calibration, route files, `.pt` → `.onnx` |

## Hardware this assumes

- **Camera: one Arducam IMX477 USB3** at the windshield top centre, **1.50 m above the
  ground** (the height the model was trained at), looking level and straight ahead,
  1920×1080 MJPEG. It must cover ±29.4° horizontally and +18.4°/−12.9° vertically
  (comma's wide frame). A ~4 mm low-distortion lens gives ~73°×45° at f ≈ 1290 px and covers
  both frames. **Check any lens with `python -m gem_drive.calibrate check front_cam.json`.**
  A narrower lens (< ~60°) cannot fill the wide frame.
- **GNSS:** the two simpleRTK2B (ZED-F9P) in moving-baseline: rover NMEA GGA/RMC/GST at
  10 Hz, heading UBX-NAV-RELPOSNED at 10 Hz, plus an NTRIP caster for RTK corrections.
  The supervisor only drives at full speed with **RTK FIXED**: float/DGNSS → 0.8 m/s, worse → stop.
- **DBW:** CANable/Jetson can0 at 500 kbps to both Teensies running `motion_teensy` +
  `pedals_teensy` (**not** the bench firmwares the USB-serial teleop uses).
- **No IMU yet:** yaw rate comes from measured steering × speed. The EKF also estimates
  a gyro bias, so a BNO086/VN-100 can be fed in later without other changes.

## Install on the Jetson (JetPack 6: Ubuntu 22.04, Python 3.10)

```bash
cd ~/golf-cart-code/Software/gem_drive
sudo apt install python3-opencv            # JetPack's OpenCV, not the pip wheel
pip install python-can pyserial
pip install onnxruntime-gpu                # the JetPack-6 wheel from the Jetson Zoo / jetson-ai-lab index
pip install --no-deps -e .
# models: copy from the dev machine (not in git)
scp mac:.../Sim/sidewalk_sim/models/sidewalk_r2.onnx ~/models/
```

Export a new checkpoint on the dev machine: `python -m gem_drive.export_onnx models/sidewalk_rN.pt`.
It refuses to write a file that doesn't match the PyTorch outputs.

## Bring-up, in order (don't skip steps)

0. **Desk (dev machine), every change:**
   ```bash
   cd Sim/sidewalk_sim
   .venv/bin/python -m gemsys.selftest           # 25 firmware SIL checks
   .venv/bin/python -m gemsys.test_cart_runtime  # THIS runtime vs the SIL firmware, 9 checks
   .venv/bin/python -m gemsys.test_boundary      # runtime imports nothing from the sim
   ```
1. **Flash + bench-check both Teensies** (USB to the Jetson or a laptop; CAN through the
   CANable or the Jetson's can0):
   ```bash
   python -m gem_drive.teensy register        # once: plug them in one at a time (motion, then pedals)
   python -m gem_drive.teensy bringup --can can0          # waits for both -> pio build -> flash each -> check
   python -m gem_drive.teensy bringup --can slcan:/dev/cu.usbmodemXXXX   # same from a Mac + CANable (slcan fw)
   python -m gem_drive.teensy list | check | monitor      # any time
   ```
   The check passes when both consoles report at 1 Hz without rebooting, the Pedals throttle relay
   is off with DBW throttle at 0, and on CAN both MCU heartbeats, `ESTOP_STATE` and `STEER_STATUS`
   arrive. It sends only a DISENGAGED heartbeat, so nothing moves. On the bench, the faults for a
   missing EPAS, brake or E-stop loop are listed but don't fail the check.
   On Linux/Jetson first: `sudo cp 00-teensy.rules /etc/udev/rules.d/` (from pjrc.com/teensy) and
   `sudo usermod -aG dialout $USER`, else the ports and the bootloader need root.
   A board whose role is unknown is never flashed. After the tool, run the actuator bench steps in
   `Software/firmware/README.md`. Stop the ROS teleop stack first: **one program owns
   can0.** `gem_drive.cart` refuses to start if it hears another heartbeat.
2. **Camera:** mount it, then calibrate (`python -m gem_drive.calibrate --help`): intrinsics from
   a checkerboard, then the mount pitch/yaw from the horizon line in a shadow run's `dash.mp4`.
3. **Route:** drive it by hand once in shadow mode with RTK FIXED, then
   `python -m gem_drive.mission --from-log runs/<run>/log.jsonl -o route.json`. Mark road
   stretches `"surface": "road"` to hand them to comma's stock model.
4. **Shadow mode, many times:** the model runs live while a human drives. **Nothing is
   transmitted.** Review `runs/<run>/dash.mp4` (planned path, sidewalk edges, pedestrian box)
   and `log.jsonl`.
   ```bash
   python -m gem_drive.cart --shadow --mission route.json --camera-calib front_cam.json \
       --weights ~/models/sidewalk_r2.onnx --ntrip ntrip.json
   ```
5. **Wheels off the ground** (jack stands): drop `--shadow`. Press dash ARM, then X on the pad to
   engage, and hold RB. Check steering/throttle/brake follow, then BACK (soft e-stop),
   the wireless e-stop, the brake pedal and a wheel grab.
6. **Supervised driving:** only with FAU Risk Management approval, on a closed course,
   with a safety driver and walking pace first. Phase-1 rules apply: a hardware e-stop only
   coasts the cart until the fail-engage brake exists.

## Known gaps (as of 2026-12-18)

- **The sidewalk model is not good enough yet.** In sim closed loop it finishes about 1 in 3
  test routes and sometimes clips objects. It needs more DAgger rounds, and then data from
  FAU's real sidewalks (shadow-mode recordings) before it drives anywhere.
- **Throttle model is a guess.** `dbw.py` `GEM_V_TOP`/`GEM_K_SPEED` come from a pedal-voltage sweep,
  not a speed test. Tune on jack stands, then at walking pace.
- **Brake linkage not fitted** (Kar-Tech kit 1A0018A), so autonomous braking doesn't stop the
  cart yet. Brake positions in `kartech_brake.h` are placeholders until it is.
- **F710 out of range is not detected** (only an unplugged receiver is). The wireless
  e-stop is the guard; see `gamepad.py`.
- **Camera height/angle must match training** (1.50 m, level). A different mount needs new
  training data from that viewpoint.
