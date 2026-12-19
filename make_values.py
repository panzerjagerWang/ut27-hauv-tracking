"""web_v2/values.json from code/runs/results.json; verdicts.json holds the verdict table shared with Table III of the paper."""
import json
from pathlib import Path
W = Path(__file__).resolve().parent; r = json.loads((W.parent/'code/runs/results.json').read_text())
if not (W.parent/'code/runs/results.json').exists(): raise SystemExit
c = r['cells']; N = dict(vision='Vision', px4='PX4 (satellite)', imu='Inertial', radar='Ideal rangefinder')
best = max(d['air'] for d in c.values())
row = lambda h: ''.join(f"<td>{'<strong>' if (h, g) == ('vision', 'fused') else ''}{c[f'{h}|{g}|coordinates']['air']} ({c[f'{h}|{g}|coordinates']['cross']}){'</strong>' if (h, g) == ('vision', 'fused') else ''}</td>" for g in ('stereo', 'mono', 'fused', 'plane'))
rows = ''.join(f'<tr><th scope="row">{N[h]}</th>{row(h)}</tr>' for h in ('px4', 'imu', 'vision', 'radar'))
v = json.loads((W/'verdicts.json').read_text())
b, p = c['vision|fused|coordinates'], c['px4|fused|coordinates']
out = dict(flights=f"{r['flights']:,}", headline='Height and range decide. The law matters less.',
    headline_note=f"With the same range and law, vision height tracked the target in air in {b['air']} of 100 flights against {p['air']} for the PX4 height.",
    table_rows=rows, criterion='Aerial success: within 1 m of the 2.1 m standoff for at least 70% of the last 10 s, never above 4 m, never closer than 0.8 m. Full mission: the target is also detected again under water and is within 4 m during the last 5 s.',
    verdict_rows=''.join(f'<tr><td>{a}</td><td>{e}</td><td>{o}</td></tr>' for a, e, o in v),
    deploy_note='A language model may name one of five goals. Fixed rules, a setpoint gate and the PX4 controllers do the rest.',
    limits='All success counts come from simulation with nominal hydrodynamics. The lake data come from one manual flight. The full chain has not flown autonomously yet.')
(W/'values.json').write_text(json.dumps(out, indent=1)); print(out['headline_note'])
