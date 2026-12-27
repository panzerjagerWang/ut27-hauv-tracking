# HAUV target tracking: which components matter

**Which Perception and State Representation Components Matter for HAUV Target Tracking?**
UT27 Student Poster Competition

**Jiaqing Wang**<sup>1</sup> (corresponding author), Ruixuan Hu<sup>1</sup>, Hexiong Zhou<sup>1</sup>, Zheng Zeng<sup>1,2</sup>

<sup>1</sup> State Key Laboratory of Submarine Geoscience, Key Laboratory of Polar Ecosystem and Climate Change, Ministry of Education, Shanghai Key Laboratory of Polar Life and Environment Sciences, and School of Oceanography, Shanghai Jiao Tong University, Shanghai 200240, China
<br><sup>2</sup> Observation and Research Station for Marine Risk and Hazard Management at Daya Bay, Ministry of Natural Resources, China

[Project page](https://panzerjagerwang.github.io/ut27-hauv-tracking/)

A hybrid aerial underwater vehicle (HAUV) takes off from the shore, finds a red target submarine, tracks it in air and follows it into the water. We fly 48 combinations of height source, ranging method and guidance law on the velocity, attitude and rate controllers built into PX4 1.17. No part of the control chain is learned. The study reports the combinations that fail together with those that work.

## Contents

| Path | Content |
|---|---|
| `code/ut27track/` | Target filter, height filter, ranging methods, guidance laws, setpoint gate, rule table and mission logic |
| `code/tests/` | Unit tests of the mission logic with a synthetic vehicle |
| `code/analyze.py` | Tables and paired tests from the per-flight results |
| `results/` | One JSON line per flight: main study, gate, mission, underwater velocity, strict height and the repeated set |
| `site_data.json` | Every number shown on the project page, computed from the per-flight results |
| `verdicts.json` | Outcome of each tested technique as listed on the page |
| `build_site.py`, `page.html` | Write `docs/index.html` from the two files above |
| `docs/` | Project page with figures, short clips of logged flights and the video |
| `deploy/` | The part of the onboard package that belongs to this study: onboard loop, start and stop scripts for the Jetson and the laptop, mission settings |
| `field/` | Data from the physical vehicle: one manual lake flight with telemetry, sensor logs and stereo images, and two bench runs of the onboard package |

The simulator NezhaSim2, its PX4 interface and the simulated trial loop are not part of this repository. The vehicle bridge, the stereo detector and its weights are not part of it either.

## Run

```bash
pip install numpy scipy pytest
python -m pytest code/tests
python code/analyze.py
python field/lake_20261122/lake_height.py
python field/bench_20261223/bench_timing.py
```

## Scope

- All success counts come from simulation. The vehicle model uses nominal hydrodynamics.
- The lake data in the paper come from one manual flight. The full chain has not flown autonomously yet.
- The code has no flight clearance. Do not run it on a vehicle without a safety pilot and an independent motor stop.

## License

Code: BSD-3-Clause, see [LICENSE](LICENSE). Text, figures, video and the data in `field/`: all rights reserved by the authors.
