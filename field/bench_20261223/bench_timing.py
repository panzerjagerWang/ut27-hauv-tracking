"""Detector timing of the two bench runs on the vehicle computer (Jetson Orin NX), from detections.jsonl.
ms is the processing time of one stereo pair, lag_s the age of the image when its result is ready, and the period is the
time between two results. The first pass of a run loads the model and is left out."""
import json, sys
from pathlib import Path
import numpy as np
P = Path(__file__).resolve().parent
for run in sorted(P.glob('run_*')):
    rows = [json.loads(l) for l in open(run/'detections.jsonl')][1:]
    ms, lag, wall = (np.array([r[k] for r in rows]) for k in ('ms', 'lag_s', 'wall')); period = np.diff(wall)
    q = lambda a: 'median %.3f, 95%% %.3f, max %.3f' % (np.median(a), np.percentile(a, 95), a.max())
    watts = json.loads((run/'power_total.json').read_text()); llm = [json.loads(l) for l in open(run/'ut27.jsonl') if '"latency_s"' in l]
    print(f'{run.name}: {len(rows)} passes in {wall[-1]-wall[0]:.0f} s, {(len(rows)-1)/(wall[-1]-wall[0]):.2f} per second')
    print('  processing (s):', q(ms/1000)); print('  delay (s):     ', q(lag)); print('  period (s):    ', q(period))
    print('  board power (W): %.1f' % (watts['joules']['VDD_IN']/watts['seconds']), '| stereo detections:', sum(len(r['detections']) for r in rows))
    if llm: print('  language model answers (s):', [r['latency_s'] for r in llm])
