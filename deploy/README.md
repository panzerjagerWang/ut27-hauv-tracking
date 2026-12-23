# Deployment on the vehicle

This folder holds the part of the onboard package that belongs to this study. It runs on the Jetson Orin NX of the vehicle and is started from a Windows laptop.

| Path | Content |
|---|---|
| `jetson/ut27_onboard.py` | Onboard loop at 10 Hz. It reads PX4, the depth gauge and the detections, runs `code/ut27track` and sends velocity setpoints to PX4 in offboard mode |
| `jetson/control.sh` | `setup`, `selftest`, `start`, `say`, `stop` and `status` on the Jetson |
| `jetson/setup_gpu_env.sh` | Builds the Python environment with the CUDA build of PyTorch |
| `tools/selftest.py` | Loads the detector and the language model on the Jetson and times both |
| `configs/ut27.json` | Mission settings and limits of the field trial |
| `configs/site_start.json` | Start pose on the shore |
| `laptop/` | Four `.bat` files and one PowerShell script. They update the package over SSH, start a run, send an operator sentence, stop the run and copy the data back |
| `make_manifest.py` | Writes the file list that the laptop script compares with the Jetson |

## What is not here

The package on the vehicle also contains the PX4 hub, the vehicle bridge, the stereo detector with its weights, the camera model and the water-thruster driver. These files come from a companion project that is not released yet. This folder therefore does not run alone. `control.sh` shows where each of these programs is started.

The laptop script holds two placeholders, the Tailscale address and the SSH host key of the Jetson. The onboard copy of `ut27track` is identical to `code/ut27track`.

## Control chain

- Mission layer: a menu choice, or one operator sentence read by Qwen3 4B into one goal of a closed list (TRACK, DIVE, HOLD, LAND, HANDOVER). A rule table checks the goal.
- Guidance: `code/ut27track` computes a velocity and yaw-rate setpoint and passes it through the setpoint gate.
- Control: the velocity, attitude and rate controllers built into PX4. No controller is learned.

The language model runs on Ollama (`/api/chat`) or on a llama.cpp server (`/completion`) with the same model file. On the Jetson it runs on llama.cpp.

## Safety rules in the code

- The program never arms the vehicle. A safety pilot arms it and can take over at any time.
- The default mode only logs. The setpoints are computed and recorded and are not sent.
- Height ceiling 4 m, fence 25 m, minimum distance 1.2 m to the target.
- Descent from 14 s in air and motor stop at 20 s in air.
- The water thrusters receive zero after the vehicle leaves the water.

## What has been checked

| Check | Result |
|---|---|
| Unit tests of the mission logic (`code/tests`) | Pass |
| Software in the loop with PX4 1.17 | Take-off, tracking and motor stop at 20 s ran as designed |
| Load and self-test on the Jetson, 2026-12-23 | Detector 65 ms per stereo pair on the graphics processor, language model 4 of 4 test sentences right in under 1 s each |
| Two bench runs on the vehicle in log-only mode, 2026-12-23 | Loop period 100 ms, no setpoint sent, vehicle never armed. Logs in `field/bench_20261223` |

Not done yet: a run in automatic mode, hardware in the loop with the Pixhawk, an autonomous flight and the stereo calibration on the vehicle.

Two findings from the bench runs are worth knowing. A sentence with two steps, such as track first and then dive, is read as its first step. With the lens covered, the detector reported four false detections in 179 s, one of them above the confidence gate.
