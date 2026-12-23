"""Offline run of the onboard height filter (code/ut27track/estimation.py, unchanged) on the manual lake flight of
2026-11-22. References that do not use the camera: the launch stage 1.5 m over the water and the splash-down (height 0).
Prints the height of each source at the splash and compares the traces with height_comparison.json."""
import csv, json, sys
from pathlib import Path
import numpy as np
P = Path(__file__).resolve().parent; sys.path.insert(0, str(P.parents[1]/'code'))
from ut27track.estimation import HeightFilter, euler_matrix, FX, HALF_W, HALF_H
LAUNCH, LIFT, SPLASH, DELAY = 1.5, 34.27, 64.5, .4      # stage height (m), lift-off, splash-down, detector delay (s)


def table(name, columns):
    with open(P/'telemetry'/name) as h: return np.array([[float(r[c]) for c in ['t_s']+columns] for r in csv.DictReader(h)])


acc, att, pos = table('highres_imu.csv', ['xacc', 'yacc', 'zacc']), table('attitude.csv', ['roll', 'pitch', 'yaw']), table('local_position_ned.csv', ['z', 'vz'])
acc[:, 2:] *= -1; att[:, 2:] *= -1; pos[:, 1:] *= -1    # forward, right, down to forward, left, up
att[:, 3] = np.unwrap(att[:, 3])
pose = lambda t: euler_matrix(*[np.interp(t, att[:, 0], att[:, i]) for i in (1, 2, 3)])
up = np.array([(pose(t)@a)[2]-9.80665 for t, *a in acc])
detections = []
for l in open(P/'onboard/detector_replay.jsonl'):
    r = json.loads(l); x = [d for d in r['red_target'].get('targets', []) if 'dropped' not in d and d.get('range_m') and d['q'] >= .35]
    if x and LIFT < r['t'] < SPLASH:
        d = max(x, key=lambda d: d['q']); b = d['box']
        detections.append((r['t'], d['range_m'], ((b[0]+b[2])/2-HALF_W)/FX, ((b[1]+b[3])/2-HALF_H)/FX))
grid = np.arange(LIFT, SPLASH+.05, .1); out = dict(t=(grid-LIFT).round(2).tolist(), detections=len(detections))
for source in ('px4', 'imu', 'vision'):
    f, h, lift, trace, todo = HeightFilter(source, LAUNCH), [], 0., {}, list(detections)
    for t in grid:
        sel = (acc[:, 0] > t-.1) & (acc[:, 0] <= t)
        f.predict(np.interp(t, pos[:, 0], pos[:, 1]), np.interp(t, pos[:, 0], pos[:, 2]), float(up[sel].mean()) if sel.any() else 0., .1, 0.)
        lift += f.vz*.1; trace[round(t, 3)] = lift
        while todo and todo[0][0]+DELAY <= t:            # the result arrives 0.4 s after the image, as in the simulation
            tc, z, u, v = todo.pop(0); k = min(trace, key=lambda q: abs(q-tc)); f.target(z, (u, v), pose(tc), lift-trace[k])
        h.append(f.h)
    out[source] = np.round(h, 3).tolist(); out[source+'_at_splash'] = round(h[-1], 3); out[source+'_max'] = round(max(h), 2)
print({k: v for k, v in out.items() if not isinstance(v, list)})
ref = json.loads((P/'height_comparison.json').read_text())
print('largest difference from height_comparison.json (m):', max(float(np.abs(np.array(out[s])-np.array(ref[s])).max()) for s in ('px4', 'imu', 'vision')))
