# Lake flight of 2026-11-22

One manual flight of Nezha-dream. A pilot flew the vehicle by remote control from a stage on the shore over the lake and into the water. The red target submarine floated in front of the stage. The onboard computer recorded and did not control.

## Time axes

- `t_s` counts seconds after the first image of the recording.
- `stamp_ns` is the sensor time stamp in nanoseconds. `t_s = stamp_ns / 1e9 - 1795335437.3`.
- Lift-off is at `t_s` = 34.27 and the splash-down at 64.5.

## Files

| Path | Content |
|---|---|
| `telemetry/*.csv` | PX4 messages received over MAVLink, one file per message type with the MAVLink field names and units. `local_position_ned.csv` is the PX4 position estimate in its local frame |
| `onboard/imu.csv` | PX4 IMU as recorded by the onboard computer at 144 Hz, in rad/s and m/s² |
| `onboard/depth.csv` | Depth gauge at 10 Hz, in metres |
| `onboard/gnss_local.csv` | GNSS position at 10 Hz as east, north and up offsets from its first fix, in metres |
| `onboard/detector_replay.jsonl` | Offline replay of the onboard detector on the recorded image pairs, one line per processed pair with the boxes and the range of each detection |
| `images/left`, `images/right` | 198 stereo pairs at 2 Hz from `t_s` = 10 to 109, 928 by 800 pixels per eye, named by `stamp_ns`. `images/index.csv` lists them |
| `images/mask_left.png`, `mask_right.png` | Valid image area of each fisheye lens |
| `photos/shore_camera_38s.png` | Frame of a camera on the shore, 38 s into the recording |
| `photos/onboard_image.png` | Onboard image with the red target in view, cropped |
| `lake_height.py` | Runs the height filter of `code/ut27track/estimation.py` on this flight |
| `height_comparison.json` | Its result, plotted in the lake figure of the paper |

```bash
python field/lake_20261122/lake_height.py
```

The script prints the height of each source at the splash-down, where the true height is zero: 0.61 m for the vision height, 0.37 m for the PX4 height and 1.76 m for inertial integration.

## Limits

- This is one flight. The accelerometer bias of the height filter was tuned on it, so it cannot rank the height sources.
- The lake water was turbid. The camera shows no target after the water entry.
- The GNSS height drifted during the flight and the positions are offsets only. Absolute coordinates and the raw MAVLink log are not published.
- The camera recorded 30 pairs per second. This folder holds every fifteenth pair. The recording ends at 99 s, before the vehicle was taken out of the water by hand.
- The stereo pair was not calibrated on this vehicle. The replay ranges the target by its apparent size in 112 of 113 detections.
