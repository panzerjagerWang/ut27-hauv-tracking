"""Main study -> runs/results.json: success per combination and scenario, the six pre-specified exact McNemar tests with
Holm correction on the aerial success, failure reasons, and the ablation summaries when their files exist."""
import collections, json, sys
from math import comb
from pathlib import Path
import numpy as np
U = Path(__file__).resolve().parents[1]; R = U/'results'
HEIGHT, RANGING, LAW = ('px4', 'imu', 'vision', 'radar'), ('stereo', 'mono', 'fused', 'plane'), ('coordinates', 'dce', 'action_contrast')
read = lambda f: [json.loads(l) for l in open(f)] if Path(f).exists() else []
rows = {(r['height'], r['ranging'], r['law'], r['seed']): r for r in read(R/'e1/e1.jsonl')}
repeated = read(R/'e1/e1_retry.jsonl')
for r in repeated:
    k = (r['height'], r['ranging'], r['law'], r['seed'])
    if rows[k]['ended'] == 'error': rows[k] = r
good = lambda r, k='success_air': bool(r.get(k))
cell = lambda h, g, l, s=range(100): [rows[h, g, l, i] for i in s if (h, g, l, i) in rows]


def mcnemar(x, y):
    b, c = sum(p and not q for p, q in zip(x, y)), sum(q and not p for p, q in zip(x, y)); n = b+c
    return b, c, min(1., 2*sum(comb(n, i) for i in range(min(b, c)+1))/2**n) if n else 1.


def wilson(k, n, z=1.959964):
    p = k/n; c = (p+z*z/2/n)/(1+z*z/n); w = z*np.sqrt(p*(1-p)/n+z*z/4/n/n)/(1+z*z/n); return [c-w, c+w]


med = lambda v: float(np.median(v)) if len(v) else None
def reason(r):
    if good(r): return 'success'
    if r['ended'] == 'error': return 'host error'
    if r['ended'] != 'complete' and not r.get('t_dive'): return r['ended'].replace('handover: ', 'gate: ')
    if (r.get('max_height') or 0) > 4: return 'above 4 m'
    if (r.get('min_distance') or 9) < .8: return 'closer than 0.8 m'
    return 'left the 1 m band'


out = dict(flights=len(rows), repeated=len(repeated), errors=sum(r['ended'] == 'error' for r in rows.values()), cells={})
for h in HEIGHT:
    for g in RANGING:
        for l in LAW:
            c = cell(h, g, l)
            if not c: continue
            d = dict(n=len(c), air=sum(map(good, c)), cross=sum(good(r, 'success_cross') for r in c))
            for s, i in (('A', range(50)), ('B', range(50, 100))):
                x = cell(h, g, l, i); d[s] = [sum(map(good, x)), sum(good(r, 'success_cross') for r in x), len(x)]
            d['over4'] = sum((r.get('max_height') or 0) > 4 for r in c)
            for k in ('height_error', 'rmse_air', 'point_rmse_air', 'rmse_water', 'max_height'):
                d[k] = med([r[k] for r in c if r.get(k) is not None])
            d['reasons'] = dict(collections.Counter(map(reason, c)).most_common())
            out['cells'][f'{h}|{g}|{l}'] = d
TESTS = [('vision vs px4', ('vision', 'fused', 'coordinates'), ('px4', 'fused', 'coordinates')), ('vision vs imu', ('vision', 'fused', 'coordinates'), ('imu', 'fused', 'coordinates')),
         ('fused vs stereo', ('vision', 'fused', 'coordinates'), ('vision', 'stereo', 'coordinates')), ('fused vs mono', ('vision', 'fused', 'coordinates'), ('vision', 'mono', 'coordinates')),
         ('dce vs coordinates', ('vision', 'fused', 'dce'), ('vision', 'fused', 'coordinates')), ('ac vs coordinates', ('vision', 'fused', 'action_contrast'), ('vision', 'fused', 'coordinates'))]
tests = []
for name, a, b in TESTS:
    i = [s for s in range(100) if (*a, s) in rows and (*b, s) in rows]
    x, y = [good(rows[(*a, s)]) for s in i], [good(rows[(*b, s)]) for s in i]
    n10, n01, p = mcnemar(x, y); tests.append(dict(name=name, n=len(i), first=sum(x), second=sum(y), only_first=n10, only_second=n01, p=p))
worst = 0.
for k, t in enumerate(sorted(tests, key=lambda t: t['p'])): worst = max(worst, min(1., (len(tests)-k)*t['p'])); t['p_holm'] = worst
out['tests'] = tests
margin = lambda j, v: sum(d['air'] for k, d in out['cells'].items() if k.split('|')[j] == v)
out['margins'] = {v: [margin(j, v), sum(d['cross'] for k, d in out['cells'].items() if k.split('|')[j] == v), sum(d['n'] for k, d in out['cells'].items() if k.split('|')[j] == v)] for j, f in enumerate((HEIGHT, RANGING, LAW)) for v in f}
base = cell('vision', 'fused', 'coordinates')
m = collections.defaultdict(list)
for r in read(R/'ablation/mission.jsonl'): m[r['mission']].append(r)
out['mission'] = {k: dict(n=len(v), air=sum(map(good, v)), cross=sum(good(r, 'success_cross') for r in v), ended=dict(collections.Counter(r['ended'] for r in v))) for k, v in m.items()}
out['mission']['menu'] = dict(n=len(base), air=sum(map(good, base)), cross=sum(good(r, 'success_cross') for r in base))
w = read(R/'ablation/water.jsonl'); out['water_px4'] = dict(n=len(w), air=sum(map(good, w)), cross=sum(good(r, 'success_cross') for r in w), reacquired=sum(bool(r.get('reacquired')) for r in w))
out['water_model'] = dict(n=len(base), air=sum(map(good, base)), cross=sum(good(r, 'success_cross') for r in base), reacquired=sum(bool(r.get('reacquired')) for r in base))
g = read(R/'ablation/guard.jsonl'); out['guard'] = {}
for guard in (True, False):
    x = [r for r in g if r['guard'] == guard and r.get('glitch') and r['ended'] != 'error']
    hit = [r for r in x if r.get('glitch_sent') and r.get('v_after') is not None and (r.get('t_dive') is None or r['glitch_t'] < r['t_dive'])]
    out['guard'][f'glitch guard={guard}'] = dict(n=len(x), in_air=len(hit), air=sum(map(good, x)), v_before=med([r['v_before'] for r in hit if r['v_before'] is not None]), v_after=med([r['v_after'] for r in hit]),
        v_after_max=max([r['v_after'] for r in hit], default=None), stopped=sum(r['ended'].startswith('handover') for r in hit), delay=med([r['handover_t']-r['glitch_t'] for r in hit if r.get('handover_t')]),
        ended=dict(collections.Counter(r['ended'] for r in hit)))
x = [r for r in g if not r['guard'] and not r.get('glitch')]
out['guard']['no glitch guard=False'] = dict(n=len(x), air=sum(map(good, x)), cross=sum(good(r, 'success_cross') for r in x), over4=sum((r.get('max_height') or 0) > 4 for r in x))
out['guard']['no glitch guard=True'] = dict(n=len(base), air=sum(map(good, base)), cross=sum(good(r, 'success_cross') for r in base), over4=sum((r.get('max_height') or 0) > 4 for r in base), stopped=sum(r['ended'].startswith('handover') for r in base))
# Added after the main study: the height takes only detections that the target filter accepted. Same seeds as the base.
x = {r['seed']: r for r in read(R/'ablation/strict.jsonl') if r['ended'] != 'error'}; b = {s: rows['vision', 'fused', 'coordinates', s] for s in x}
side = lambda v: dict(n=len(v), air=sum(map(good, v)), cross=sum(good(r, 'success_cross') for r in v), over4=sum((r.get('max_height') or 0) > 4 for r in v),
    height_error=med([r['height_error'] for r in v if r.get('height_error') is not None]), max_height=max([r.get('max_height') or 0 for r in v], default=None))
out['strict'] = dict(strict=side(list(x.values())), base=side(list(b.values())), mcnemar=mcnemar([good(x[s]) for s in x], [good(b[s]) for s in x]))
(R/'results.json').write_text(json.dumps(out, indent=1))
if __name__ == '__main__':
    print('flights', out['flights'], 'repeated', out['repeated'], 'errors', out['errors'])
    print('%-28s %5s %5s  A air/full  B air/full  over4  h.err' % ('height|ranging|law', 'air', 'full'))
    for k, d in sorted(out['cells'].items(), key=lambda kv: -kv[1]['air']): print('%-28s %5d %5d  %2d/%2d  %2d/%2d  %3d  %s  %s' % (k, d['air'], d['cross'], *d['A'][:2], *d['B'][:2], d['over4'], d['height_error'] and round(d['height_error'], 2), dict(list(d['reasons'].items())[:4])))
    for t in tests: print(t)
    for k in ('margins', 'mission', 'guard', 'water_px4', 'water_model', 'strict'): print(k, json.dumps(out[k]))
