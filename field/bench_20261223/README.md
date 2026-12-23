# Bench runs of 2026-12-23

Two runs of the onboard package on the Jetson Orin NX of the vehicle. The vehicle stood indoors with the propellers removed and the lens covered. The package ran in log-only mode beside the recorder and the PX4 link. PX4 stayed disarmed and received no setpoint.

| Run | Detector on | Processing | Delay | Period |
|---|---|---|---|---|
| `run_0001_cpu` | central processor | 0.72 s | 0.81 s | 0.73 s |
| `run_0002_gpu` | graphics processor | 0.082 s | 0.13 s | 0.14 s |

The values are medians. `python field/bench_20261223/bench_timing.py` computes them from `detections.jsonl`.

| File | Content |
|---|---|
| `detections.jsonl` | One line per detector pass with the processing time `ms` and the image age `lag_s` |
| `detector_log.txt` | Device and image size reported by the detector |
| `ut27.jsonl` | Settings, one line per step of the 10 Hz loop and the answers of the language model |
| `ut27_summary.json` | Step count, overruns and the number of withheld setpoints |
| `power_total.json` | Energy of the board from its power monitor |

In `run_0002_gpu` the language model answered three operator sentences in 0.84 to 0.88 s while the detector used the same graphics processor.

The detector reported four false detections in `run_0002_gpu` between 59 s and 66 s although the lens was covered. Their confidence was 0.28 to 0.43, and one passed the gate of 0.35. The simulation runs the detector with a period of 0.4 s. The faster rate measured here has not been simulated.
