"""Builds docs/index.html of the project page.

Every number on the page is read from site_data.json.  When the per-flight result files of the study are next to this
folder (../code/runs, ../vio/results), site_data.json is first rebuilt from them; in the public repository it is used as is.
python3 build_site.py
"""
import glob, html, json, re, statistics
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path

W = Path(__file__).resolve().parent
U = W.parent
E = html.escape


def f(x, n=2):
    """Decimal rounding, half up, as in the paper."""
    return str(Decimal(str(round(x, 6))).quantize(Decimal(1).scaleb(-n), rounding=ROUND_HALF_UP))


# ------------------------------------------------------------------ data
def collect():
    r = json.loads((U/'code/runs/results.json').read_text())
    d = dict(flights=r['flights'], repeated=r['repeated'], cells=r['cells'], margins=r['margins'], tests=r['tests'],
             mission=r['mission'], guard=r['guard'], strict=r['strict'], water_px4=r['water_px4'], water_model=r['water_model'])
    text = {}
    for x in json.loads((U/'code/runs/dev/llm_v1.json').read_text()):
        t = text.setdefault(f"{x['method']}|{x['model']}", dict(n=0, ok=0, latency=[]))
        t['n'] += 1; t['ok'] += x['answer'] == x['label']; t['latency'].append(x['latency'])
        if x['label'] in ('LAND', 'HANDOVER'): t['safety'] = t.get('safety', 0)+1; t['safety_missed'] = t.get('safety_missed', 0)+(x['answer'] != x['label'])
    for t in text.values(): t['latency'] = round(statistics.median(t['latency']), 2)
    d['text'] = text
    v = []
    for f in sorted(glob.glob(str(U/'vio/results/*.txt'))):
        s = open(f).read(); v.append(json.loads(s[s.find('{'):]))
    med = lambda m, k: round(statistics.median(x[m][k] for x in v), 2)
    d['vio'] = dict(n=len(v), air_speed=med('air', 'speed_rmse'), air_still=med('air', 'still_speed_rmse'), air_height=med('air', 'height_rmse'),
                    water_speed=med('water', 'speed_rmse'), water_still=med('water', 'still_speed_rmse'),
                    water_still_better=sum(x['water']['still_speed_rmse'] < x['water']['speed_rmse'] for x in v),
                    ms=round(statistics.median(x['ms'] for x in v)), px4_air_speed=0.10, vision_air_height=0.54)   # the last two as stated in the paper
    k = json.loads((U/'code/runs/lake_height.json').read_text())
    d['lake'] = {a: k[a] for a in ('detections', 'px4_at_splash', 'imu_at_splash', 'vision_at_splash', 'px4_max', 'imu_max', 'vision_max')}
    wet = [i for i, t in enumerate(k['t']) if t >= 28.6-1e-6]           # the vehicle lies on the water from 28.6 s (shore video) to the end of the record
    d['lake']['wet'] = {s: [round(min(k[s][i] for i in wet), 2), round(max(k[s][i] for i in wet), 2)] for s in ('px4', 'imu', 'vision')}
    sens = json.loads((U/'paper/stages/sens.json').read_text())
    d['nav'] = {key: {a: sens[key][a] for a in ('air', 'cross', 'over4', 'water')} for key in sens if key.startswith(('gnss|', 'imu|'))}
    logged = {}
    for line in open(U/'code/runs/ablation/log.jsonl'):
        x = json.loads(line); g = logged.setdefault(x['log'], [0, 0, 0]); g[0] += bool(x['success_air']); g[1] += bool(x['success_cross']); g[2] += 1
    d['logged'] = logged
    (W/'site_data.json').write_text(json.dumps(d, indent=1, sort_keys=True))


if (U/'code/runs/results.json').exists():
    collect()
D = json.loads((W/'site_data.json').read_text())
C = D['cells']
cell = lambda h, g, l: C[f'{h}|{g}|{l}']
BASE = cell('vision', 'fused', 'coordinates')
assert BASE['air'] == D['guard']['no glitch guard=True']['air'] == D['mission']['menu']['air'] == D['strict']['base']['air']

HEIGHT = dict(px4='PX4, satellite', imu='Inertial', vision='Vision', radar='Ideal rangefinder')
RANGE = dict(stereo='Stereo', mono='Mono size', fused='Fused', plane='Plane')
LAW = dict(coordinates='Coordinates', dce='DCE', action_contrast='Action Contrast')


# ------------------------------------------------------------------ small html helpers
def table(head, rows, caption=None, cls='', foot=None):
    h = ''.join(f'<th scope="col"{" class=num" if n else ""}>{t}</th>' for t, n in head)
    b = ''
    for row in rows:
        b += '<tr>'
        for i, c in enumerate(row):
            if c is None: continue
            if isinstance(c, tuple): b += f'<th scope="rowgroup" rowspan="{c[1]}" class="rowgrp">{c[0]}</th>'
            elif i == 0 or (i == 1 and (row[0] is None or isinstance(row[0], tuple))): b += f'<th scope="row">{c}</th>'
            else: b += f'<td{" class=num" if head[i][1] else ""}>{c}</td>'
        b += '</tr>'
    cap = f'<caption>{caption}</caption>' if caption else ''
    ft = f'<p class="table-note">{foot}</p>' if foot else ''
    return f'<div class="table-card {cls}"><div class="table-scroll"><table>{cap}<thead><tr>{h}</tr></thead><tbody>{b}</tbody></table></div>{ft}</div>'


def figure(src, alt, caption, cls='', w=None, h=None):
    size = f' width="{w}" height="{h}"' if w else ''
    return (f'<figure class="fig {cls}"><a class="plate" href="{src}" target="_blank" rel="noopener"><img src="{src}" alt="{E(alt)}" loading="lazy"{size}></a>'
            f'<figcaption>{caption}</figcaption></figure>')


def clip(name, caption, labels=(), tag='Simulated test · NezhaSim2', cls='', ratio='16/9'):
    lab = ''.join(f'<span style="left:{x}%">{E(t)}</span>' for x, t in labels)
    return (f'<figure class="fig clip {cls}"><div class="clip-box" style="aspect-ratio:{ratio};background-image:url(clips/{name}.jpg)">'
            f'<video muted loop playsinline preload="none" poster="clips/{name}.jpg" data-autoplay><source src="clips/{name}.mp4" type="video/mp4"></video>'
            f'<div class="clip-labels">{lab}</div><span class="clip-tag">{E(tag)}</span></div><figcaption>{caption}</figcaption></figure>')


def chip(text):
    kind = 'good' if text.startswith('Works') else 'bad' if text.startswith(('Fails', 'Unsafe')) else 'warn'
    icon = dict(good='✓', bad='✕', warn='–')[kind]
    return f'<span class="chip {kind}"><i aria-hidden="true">{icon}</i>{E(text)}</span>'


def origin(text):
    kind = 'good' if text.startswith('Measured') else 'warn' if text.startswith('Fitted') else 'bad'
    return f'<span class="chip plain {kind}">{E(text)}</span>'


# ------------------------------------------------------------------ charts (inline SVG)
def nested_bars(rows, title, width=560, label_w=150, unit='of 100', vmax=100):
    """rows: (label, air, full, tip). The pale bar is the aerial count, the dark bar inside it the full missions."""
    rh, top = 34, 8
    H = top + rh*len(rows) + 26
    x0, x1 = label_w, width - 64
    sx = lambda v: x0 + (x1 - x0)*v/vmax
    s = [f'<svg class="chart" viewBox="0 0 {width} {H}" role="img" aria-label="{E(title)}">']
    for t in (0, 25, 50, 75, 100):
        s.append(f'<line class="grid" x1="{sx(t):.1f}" x2="{sx(t):.1f}" y1="{top}" y2="{H-22}"/><text class="tick" x="{sx(t):.1f}" y="{H-7}" text-anchor="middle">{t}{"%" if unit == "%" else ""}</text>')
    for i, (lab, a, f, tip) in enumerate(rows):
        y = top + i*rh + 7
        s.append(f'<g class="mark" data-tip="{E(tip)}"><rect class="hit" x="0" y="{y-7}" width="{width}" height="{rh}"/>'
                 f'<text class="lab" x="{x0-10}" y="{y+14}" text-anchor="end">{E(lab)}</text>'
                 f'<path class="b-air" d="{bar(x0, y, sx(a)-x0, 20)}"/><path class="b-full" d="{bar(x0, y+5, sx(f)-x0, 10)}"/>'
                 f'<text class="val" x="{sx(a)+7:.1f}" y="{y+14}">{a:g}{"%" if unit == "%" else ""}</text></g>')
    s.append(f'<line class="axis" x1="{x0}" x2="{x0}" y1="{top}" y2="{H-22}"/></svg>')
    return ''.join(s)


def bar(x, y, w, h, r=4):
    w = max(w, 0.01); r = min(r, w, h/2)
    return f'M{x:.1f},{y:.1f}h{w-r:.1f}a{r},{r} 0 0 1 {r},{r}v{h-2*r:.1f}a{r},{r} 0 0 1 -{r},{r}h-{w-r:.1f}z'


OUT = [('success', 'Success', 'c1'), ('left the 1 m band', 'Left the 1 m band', 'c2'), ('above 4 m', 'Above 4 m', 'c3'),
       ('water contact', 'Touched the water', 'c4'), ('target not found', 'Target not found', 'c5')]


def outcome_bars(rows, title, width=560, label_w=118):
    """rows: (label, reasons dict of 100 flights)."""
    rh, top = 36, 4
    H = top + rh*len(rows) + 2
    x0, x1 = label_w, width - 8
    s = [f'<svg class="chart" viewBox="0 0 {width} {H}" role="img" aria-label="{E(title)}">']
    for i, (lab, reasons) in enumerate(rows):
        y = top + i*rh + 5; x = x0
        seg = [(n, c, reasons.get(k, 0)) for k, n, c in OUT]
        seg.append(('Other stop', 'c0', sum(v for k, v in reasons.items() if k not in [o[0] for o in OUT])))
        assert sum(v for _, _, v in seg) == 100, (lab, reasons)
        s.append(f'<text class="lab" x="{x0-10}" y="{y+16.5}" text-anchor="end">{E(lab)}</text>')
        for n, c, v in seg:
            if not v: continue
            w = (x1 - x0)*v/100
            s.append(f'<g class="mark" data-tip="{E(lab)} · {E(n)}: {v} of 100 flights"><rect class="{c}" x="{x+1:.1f}" y="{y}" width="{max(w-2, 1):.1f}" height="24" rx="3"/>'
                     + (f'<text class="in {c}t" x="{x+w/2:.1f}" y="{y+16.5}" text-anchor="middle">{v}</text>' if w > 24 else '') + '</g>')
            x += w
    s.append('</svg>')
    leg = ''.join(f'<span><i class="{c}"></i>{E(n)}</span>' for _, n, c in OUT) + '<span><i class="c0"></i>Other stop</span>'
    return ''.join(s) + f'<div class="legend">{leg}</div>'


def chart_card(title, sub, body, legend=''):
    return f'<div class="chart-card"><h4>{title}</h4><p class="chart-sub">{sub}</p>{body}{legend}</div>'


NEST_LEGEND = '<div class="legend"><span><i class="b-air"></i>Tracked in air</span><span><i class="b-full"></i>Full mission</span></div>'

# ------------------------------------------------------------------ sections
m = D['margins']; pct = lambda k: (round(100*m[k][0]/m[k][2]), round(100*m[k][1]/m[k][2]))
margin_chart = ''
for name, keys, names, sub in (('Height source', ('radar', 'vision', 'px4', 'imu'), HEIGHT, '12 combinations, 1,200 flights each'),
                               ('Ranging method', ('fused', 'mono', 'plane', 'stereo'), RANGE, '12 combinations, 1,200 flights each'),
                               ('Guidance law', ('action_contrast', 'coordinates', 'dce'), LAW, '16 combinations, 1,600 flights each')):
    rows = [(names[k], pct(k)[0], pct(k)[1], f'{names[k]}: tracked in air in {m[k][0]:,} of {m[k][2]:,} flights ({pct(k)[0]}%), full mission in {m[k][1]:,} ({pct(k)[1]}%)') for k in keys]
    margin_chart += chart_card(name, sub, nested_bars(rows, name, width=360, label_w=118, unit='%'))

outcome_h = outcome_bars([(HEIGHT[h], cell(h, 'fused', 'coordinates')['reasons']) for h in ('radar', 'vision', 'px4', 'imu')], 'Outcome of the aerial phase by height source')
outcome_r = outcome_bars([(RANGE[g], cell('vision', g, 'coordinates')['reasons']) for g in ('fused', 'mono', 'plane', 'stereo')], 'Outcome of the aerial phase by ranging method')

# Table II as a heat table
heat = '<div class="table-card heat"><div class="table-scroll"><table><caption>Successes of 100 flights for each of the 48 combinations. Hover a cell for the split by scenario, the flights above 4 m and the median height error.</caption><thead><tr><th rowspan="2" scope="col">Height</th><th rowspan="2" scope="col">Ranging</th>'
heat += ''.join(f'<th colspan="2" scope="colgroup" class="grp">{LAW[l]}</th>' for l in LAW) + '</tr><tr>' + '<th class="num" scope="col">Air</th><th class="num" scope="col">Full</th>'*3 + '</tr></thead><tbody>'
for h in ('px4', 'imu', 'vision', 'radar'):
    for i, g in enumerate(RANGE):
        heat += f'<tr class="{"first" if i == 0 else ""}">' + (f'<th scope="rowgroup" rowspan="4" class="rowgrp">{HEIGHT[h]}</th>' if i == 0 else '') + f'<th scope="row">{RANGE[g]}</th>'
        for l in LAW:
            c = cell(h, g, l)
            tip = (f'{HEIGHT[h]} · {RANGE[g]} · {LAW[l]} — air {c["air"]}, full {c["cross"]} of 100. Scenario A {c["A"][0]}/{c["A"][1]}, scenario B {c["B"][0]}/{c["B"][1]} of 50. '
                   f'{c["over4"]} flights above 4 m. Median height error {f(c["height_error"])} m.')
            for key in ('air', 'cross'):
                v = c[key]; base = ' base' if (h, g, l) == ('vision', 'fused', 'coordinates') else ''
                heat += f'<td class="num hc{" hot" if v >= 50 else ""}{base}" style="--v:{v}" data-tip="{E(tip)}">{v}</td>'
        heat += '</tr>'
heat += '</tbody></table></div><p class="table-note">Air: tracked the target in air. Full: also followed it under water. The outlined pair is the base combination.</p></div>'

TESTN = {'vision vs px4': ('Vision height', 'PX4 height'), 'vision vs imu': ('Vision height', 'Inertial height'), 'fused vs stereo': ('Fused range', 'Stereo range'),
         'fused vs mono': ('Fused range', 'Mono size'), 'dce vs coordinates': ('DCE', 'Coordinates'), 'ac vs coordinates': ('Action Contrast', 'Coordinates')}
fp = lambda p: '&lt; 0.001' if p < 0.001 else f(p, 3) if p < 0.1 else f(p)
tests = table([('Comparison', 0), ('Successes', 1), ('Only the first', 1), ('Only the second', 1), ('p, Holm', 1), ('Reading', 0)],
              [(f'{TESTN[t["name"]][0]} against {TESTN[t["name"]][1]}', f'{t["first"]} against {t["second"]}', t['only_first'], t['only_second'], fp(t['p_holm']),
                'Different' if t['p_holm'] < 0.05 else 'No significant difference') for t in D['tests']],
              'Six paired comparisons fixed before the flights. Exact McNemar test on the aerial success over 100 shared seeds with the Holm correction.')

M = D['mission']; T = D['text']
MROWS = [('menu', 'Menu', None), ('keyword', 'Keywords, rules', 'keyword+rules|-'), ('goal@qwen3:1.7b', 'Qwen3 1.7B, goal and rules', 'LLM goal+rules|qwen3:1.7b'),
         ('full@qwen3:1.7b', 'Qwen3 1.7B, direct', 'LLM|qwen3:1.7b'), ('goal@qwen3:4b', 'Qwen3 4B, goal and rules', 'LLM goal+rules|qwen3:4b'), ('full@qwen3:4b', 'Qwen3 4B, direct', 'LLM|qwen3:4b')]
mission_chart = chart_card('Flights with one operator sentence per phase', '100 flights per interpreter on the seeds of the base combination',
                           nested_bars([(n.replace(' and rules', '').replace(', rules', ''), M[k]['air'], M[k]['cross'],
                                         f'{n}: tracked in air in {M[k]["air"]} of 100 flights, full mission in {M[k]["cross"]}') for k, n, _ in MROWS], 'Mission layer', width=480, label_w=124), NEST_LEGEND)
mission_table = table([('Interpreter', 0), ('Air', 1), ('Full', 1), ('Text cases', 1), ('Answer time', 1)],
                      [(n, M[k]['air'], M[k]['cross'], f'{T[t]["ok"]} of {T[t]["n"]}' if t else '—', (f'{f(T[t]["latency"])} s' if T[t]['latency'] else '&lt; 0.01 s') if t else '—') for k, n, t in MROWS],
                      'Mission layer, 100 flights per row.', cls='tight',
                      foot='Menu: no language. Goal and rules: the model names one of five goals and a rule table chooses the behavior. Direct: the model answers with the behavior. Text cases: 150 operator sentences in English and Chinese with a vehicle state, labelled by the rule table. Answer time: median on the desktop computer of the simulation.')

G = D['guard']; S = D['strict']
gate = table([('Condition', 0), ('Setpoint gate', 0), ('Air', 1), ('Full', 1), ('Flights above 4 m', 1)],
             [('No injected error', 'On', G['no glitch guard=True']['air'], G['no glitch guard=True']['cross'], G['no glitch guard=True']['over4']),
              ('No injected error', 'Off', G['no glitch guard=False']['air'], G['no glitch guard=False']['cross'], G['no glitch guard=False']['over4']),
              ('Velocity error of 11 m/s for 0.5 s', 'On', G['glitch guard=True']['air'], '—', '—'),
              ('Velocity error of 11 m/s for 0.5 s', 'Off', G['glitch guard=False']['air'], '—', '—')],
             'Setpoint gate on the base combination, 100 flights per row.',
             foot=f'With the injected error the vehicle tracked in air in {G["glitch guard=True"]["air"]} flights with the gate against {G["glitch guard=False"]["air"]} without it. The rows without the error come from two batches, and their difference lies within the variation between runs.')
strict = table([('Height filter', 0), ('Air', 1), ('Full', 1), ('Flights above 4 m', 1), ('Highest flight', 1), ('Median height error', 1)],
               [('Every detection corrects the height', S['base']['air'], S['base']['cross'], S['base']['over4'], f'{f(S["base"]["max_height"])} m', f'{f(S["base"]["height_error"])} m'),
                ('Only detections accepted by the target filter', S['strict']['air'], S['strict']['cross'], S['strict']['over4'], f'{f(S["strict"]["max_height"])} m', f'{f(S["strict"]["height_error"])} m')],
               'Height filter and false detections, 100 flights on the same seeds. The second row was added after the main study.')

V = D['vio']
vel = table([('Velocity source', 0), ('Phase', 0), ('Measure', 0), ('Value', 1)],
            [('PX4 estimate', 'Air', 'Median speed error', f'{f(V["px4_air_speed"])} m/s'), ('Visual-inertial odometry', 'Air', 'Median speed error', f'{f(V["air_speed"])} m/s'),
             ('Standing vehicle assumed', 'Air', 'Median speed error', f'{f(V["air_still"])} m/s'), ('Visual-inertial odometry', 'Air', 'Median height error', f'{f(V["air_height"])} m'),
             ('Vision height', 'Air', 'Median height error', f'{f(V["vision_air_height"])} m'), ('Visual-inertial odometry', 'Water', 'Median speed error', f'{f(V["water_speed"])} m/s'),
             ('Standing vehicle assumed', 'Water', 'Median speed error', f'{f(V["water_still"])} m/s'), ('PX4 estimate', 'Water', 'Full missions of 100', D['water_px4']['cross']),
             ('Model driven by the commands', 'Water', 'Full missions of 100', D['water_model']['cross'])],
            f'Velocity sources. OpenVINS ran offline on rendered images and inertial data of {V["n"]} flights, at a median of {V["ms"]} ms per frame.')

L = D['lake']
wet = lambda s: f'{f(L["wet"][s][0])} to {f(L["wet"][s][1])} m'
lake = table([('Height source', 0), ('Reading on the water', 1), ('Highest reading', 1)],
             [('PX4, satellite', wet('px4'), f'{f(L["px4_max"], 1)} m'), ('Vision', wet('vision'), f'{f(L["vision_max"], 1)} m'), ('Inertial', wet('imu'), f'{f(L["imu_max"], 1)} m')],
             f'Replay of the unchanged height filter on one manual flight over the lake with {L["detections"]} detections. The true height is zero while the vehicle lies on the water, from 28.6 s to the end of the record at 30.2 s.')
NV = D['nav']
nav = table([('Height source', 0), ('Error, share of the model', 1), ('Air', 1), ('Full', 1), ('Flights above 4 m', 1)],
            [('PX4, satellite wander', f'{round(float(x)*100)}%', NV[f'gnss|{x}']['air'], NV[f'gnss|{x}']['cross'], NV[f'gnss|{x}']['over4']) for x in ('1.00', '0.50', '0.25', '0.10')]
            + [('Inertial, accelerometer bias', f'{round(float(x)*100)}%', NV[f'imu|{x}']['air'], NV[f'imu|{x}']['cross'], NV[f'imu|{x}']['over4']) for x in ('1.0', '0.3', '0.1')],
            'Assumed navigation errors, 100 flights per row on the seeds of the main study.',
            foot='On the lake the PX4 height showed the full wander in the 35 s before the takeoff and about a tenth of it during the flight.')

verdicts = table([('Technique', 0), ('Evidence', 0), ('Outcome', 0)], [(E(a), E(e), chip(o)) for a, e, o in json.loads((W/'verdicts.json').read_text())], cls='verdicts')

SRC = [('Camera depression', '50°', 'Measured, lake'), ('Detector period and delay', '0.4 s, 0.4 s', 'Measured, detector alone'), ('Satellite height drift', '8.7 m in 300 s', 'Fitted, lake'),
       ('IMU vibration at 144 Hz', 'per axis', 'Fitted, lake'), ('Inertial height drift', '0.7 m after 5 s', 'Measured, lake'), ('Disparity noise', '1.64 pixels', 'Fitted, rendered images'),
       ('Size range noise', '17%', 'Fitted, rendered images'), ('Detection rate and false alarms', 'per medium', 'Fitted, rendered images'), ('Hydrodynamics and inertia', '', 'Nominal, from CAD'),
       ('Target speed', '0.3 to 0.5 m/s', 'Nominal')]
source = table([('Quantity', 0), ('Value', 0), ('Origin', 0)], [(a, b, origin(c)) for a, b, c in SRC], 'Where each simulated quantity comes from.', cls='tight',
               foot='The detector period and delay were measured on the central processor of the Jetson with the detector running alone. '
                    'On the vehicle the detector runs on the graphics processor beside all onboard programs. '
                    'A bench run gave a period of 0.14 s and a delay of 0.13 s.')
proto_t = table([('Item', 0), ('Setting', 0)],
                [('Flights', f'{D["flights"]:,}, from 48 combinations on 100 seeds'), ('Simulator', 'NezhaSim2 with the PX4 1.17 firmware in lockstep with the vehicle model'),
                 ('Detections', 'Drawn from a statistical model of the detector on rendered image pairs, with misses and false alarms'),
                 ('Fixed before the flights', 'Factors, seeds, success criteria and six paired comparisons'), ('Test', 'Exact McNemar test on the aerial success with the Holm correction'),
                 ('Repeated flights', f'Only when PX4 did not start, which happened {["never", "once", "twice"][D["repeated"]] if D["repeated"] < 3 else str(D["repeated"])+" times"}')], 'Protocol.')

mission_t = table([('Quantity', 0), ('Value', 0)],
                  [('Start', 'On the shore, 0.6 m above the water, nose toward the lake'), ('Target', 'Red submarine, 4 to 6.5 m ahead, 0.3 to 0.5 m/s'), ('Takeoff', 'Offboard mode selected by the start script, climb at 0.5 m/s to 2.2 m'),
                   ('Standoff', '2.1 m horizontal distance at a height of 2.5 m'), ('Aerial phase', '25 s of tracking, then the target sinks to 1.3 m'), ('Underwater phase', '15 s after the water entry'),
                   ('Command limits', '1 m/s horizontal, 0.5 m/s vertical, 0.6 rad/s yaw'), ('Setpoint gate', '4 m ceiling, 25 m fence, 1.2 m to the target')], 'Mission.')
success_t = table([('Result', 0), ('Criterion on the true states of the simulator', 0)],
                  [('Tracked in air', 'Distance within 1 m of the standoff for at least 70% of the last 10 s before the dive, height never above 4 m, distance never below 0.8 m'),
                   ('Full mission', 'Also detects the target again under water and is within 4 m of it during the last 5 s')], 'Success criteria.')
vehicle_t = table([('Item', 0), ('Value', 0)],
                  [('Vehicle', 'Nezha-dream, 2.85 kg, four rotors and four water thrusters'), ('Autopilot', 'Pixhawk 6C with PX4 1.17'), ('Onboard computer', 'Jetson Orin NX'),
                   ('Camera', 'Stereo fisheye pair, 25 mm baseline, rectified to 768 by 492 pixels, focal length 300.8 pixels'), ('Loop rates', 'PX4 in lockstep at 250 Hz, onboard loop at 10 Hz, detector at 2.5 Hz')], 'Vehicle and rates.')
factors_t = table([('Factor', 0), ('Level', 0), ('What it does', 0)],
                  [(('Height', 4), 'PX4', 'Height of PX4 since the takeoff, with the satellite receiver as reference'), (None, 'Inertial', 'Integrates the vertical specific force from the known launch height'),
                   (None, 'Vision', 'Corrects the same integration with the apparent size of the floating target'), (None, 'Ideal rangefinder', 'Downward range with 0.05 m noise, an upper bound that the vehicle does not carry'),
                   (('Ranging', 4), 'Stereo', 'Depth from the disparity over the 25 mm baseline'), (None, 'Mono size', 'Depth from the known size of the target'),
                   (None, 'Fused', 'Stereo and size combined by inverse variance in the disparity domain'), (None, 'Plane', 'Line of sight intersected with the water surface at the estimated height'),
                   (('Guidance law', 3), 'Coordinates', 'Proportional law on the estimated relative position'), (None, 'DCE', 'Scales the command by the confidence and the age of the detection'),
                   (None, 'Action Contrast', 'Picks the best of eight perturbed commands one second ahead'),
                   (('Mission layer', 1), 'Menu, keywords, Qwen3 1.7B and 4B', 'Chooses one of six behaviors, either through a rule table or directly')], 'Components under test.', cls='factors')
scen_t = table([('Scenario', 0), ('Target', 0), ('Detections', 0), ('Seeds', 0)],
               [('A', 'Moves on a straight line', 'Misses and false alarms of the detector model', '0 to 49'), ('B', 'Turns while it moves', 'The same, and all detections lost for 3 s', '50 to 99')],
               'Scenarios. Each seed fixes the target path and the sensor noise, and all 48 combinations fly the same seeds.')
repo_t = table([('Path', 0), ('Content', 0)],
               [('<code>code/ut27track/</code>', 'Target filter, height filter, ranging methods, guidance laws, setpoint gate, rule table and mission logic'),
                ('<code>code/tests/</code>', 'Unit tests of the mission logic with a synthetic vehicle'), ('<code>code/analyze.py</code>', 'Tables and paired tests from the per-flight results'),
                ('<code>results/</code>', 'One line per flight: main study, gate, mission layer, underwater velocity, strict height and the repeated set'),
                ('<code>site_data.json</code>', 'Every number shown on this page')], 'Repository.')

LG = D['logged']
stats = [(f'{D["flights"]:,}', 'closed-loop flights', '48 combinations on 100 shared seeds'),
         (f'{BASE["air"]}<small> vs {cell("px4", "fused", "coordinates")["air"]}</small>', 'vision height against PX4 height', f'flights of 100 in air; PX4 reaches {D["nav"]["gnss|0.10"]["air"]} at a tenth of the modeled satellite wander'),
         (f'{cell("vision", "stereo", "coordinates")["air"]}<small> → {BASE["air"]}</small>', 'stereo alone, then fused with size', 'the 25 mm baseline is too short at 3 m'),
         (f'{M["goal@qwen3:4b"]["air"]}<small> / {M["goal@qwen3:1.7b"]["air"]} / {M["keyword"]["air"]}</small>', 'Qwen3 4B, Qwen3 1.7B, keywords', 'flights tracked with an operator sentence'),
         (f'{BASE["air"]-BASE["cross"]}<small> of {BASE["air"]}</small>', 'lost at the water entry', 'tracked flights that did not finish under water'),
         ('0', 'learned controllers', 'PX4 1.17 flies every combination')]
stat_html = ''.join(f'<div class="stat"><strong>{a}</strong><span>{b}</span><small>{c}</small></div>' for a, b, c in stats)

STORY = [('s1_takeoff', 'Takeoff', 'to 2.2 m', 'The start script selects offboard mode. The vehicle climbs at 0.5 m/s.'),
         ('s2_search', 'Search', 'confirmed at 7 s', 'At 2.2 m it flies forward until the target is confirmed.'),
         ('s3_track', 'Track in air', '25 s', 'It holds 2.1 m to the target at a height of 2.5 m.'),
         ('s4_dive', 'Dive', 'from 32 s, wet at 40 s', 'The target sinks to 1.3 m. The vehicle descends to the water.'),
         ('s5_under', 'Track under water', '15 s', 'The rotors stop. Four water thrusters follow the target.')]
story = ''.join(f'<li><img src="assets/{f}.webp" alt="{E(n)} in the simulated flight" loading="lazy" width="960" height="540"><div><b><span>{i+1}</span>{n}</b><em>{t}</em><p>{d}</p></div></li>' for i, (f, n, t, d) in enumerate(STORY))

ABSTRACT = "A hybrid aerial-underwater vehicle can follow a submerging target only if it knows its height over the water and its distance to the target. However, tracking studies rarely cross these components, so a weak height source can hide the benefit of a good guidance law. Therefore, we compare four height sources, four ranging methods and three state representations on one mission from a shore takeoff to underwater tracking. The built-in PX4 controllers fly every combination, and a language model only names the mission goal. We fly 4,800 closed-loop simulations with detections from a noise model and navigation errors set from lake recordings. With a height filter on the apparent target size, the vehicle tracked in air in 83 of 100 flights against 29 with the PX4 height under a 4 m ceiling. Stereo ranging at the 25 mm baseline succeeded in 23 flights against 83 after fusion with the target size. The law with confidence weighting tracked in 70 flights against 83 and 86 for the other two. The tracking failed for a target at 1 m/s and lost 50 flights with a target size assumed 20% too small. At a tenth of its modeled error the PX4 height tracked in 91 flights. In an open-loop replay on a manual lake flight the chain detected the target in 84 of 151 frames. These simulation results show that a target of measured size can supply both height and range."

MATH = dict(
    stereo='<math display="block"><msub><mi>σ</mi><mi mathvariant="normal">s</mi></msub><mo>=</mo><mfrac><msub><mi>σ</mi><mi>δ</mi></msub><mrow><mi>f</mi><mi>B</mi></mrow></mfrac><msup><mi>z</mi><mn>2</mn></msup></math>',
    height='<math display="block"><msub><mi>h</mi><mi mathvariant="normal">v</mi></msub><mo>=</mo><mo>−</mo><msubsup><mi mathvariant="bold">e</mi><mn>3</mn><mo>⊤</mo></msubsup><mi mathvariant="bold">p</mi><mo>(</mo><msub><mi>z</mi><mi mathvariant="normal">m</mi></msub><mo>)</mo><mo>−</mo><msub><mi>h</mi><mi mathvariant="normal">t</mi></msub><mo>+</mo><mi mathvariant="normal">Δ</mi><mi>h</mi></math>',
    dce='<math display="block"><mi>w</mi><mo>=</mo><mi>min</mi><mo>(</mo><mn>1</mn><mo>,</mo><mi>q</mi><mo>/</mo><mn>0.35</mn><mo>)</mo><mspace width="0.2em"/><msup><mi>e</mi><mrow><mo>−</mo><mn>0.5</mn><mi>τ</mi></mrow></msup></math>')

BIB = '''@inproceedings{wang2027hauvtracking,
  title     = {Which Perception and State Representation Components Matter for {HAUV} Target Tracking?},
  author    = {Wang, Jiaqing and Hu, Ruixuan and Zhou, Hexiong and Zeng, Zheng},
  booktitle = {Proc. Int. Symp. Underwater Technology (UT), Student Poster Competition},
  address   = {Tokyo, Japan},
  year      = {2027}
}'''

page = (W/'page.html').read_text()
fill = dict(
    stats=stat_html, abstract=ABSTRACT, story=story, heat=heat, tests=tests, margin_chart=margin_chart, outcome_h=outcome_h, outcome_r=outcome_r,
    mission_chart=mission_chart, mission_table=mission_table, gate=gate, strict=strict, vel=vel, lake=lake, nav=nav, nav_px4=NV['gnss|0.10']['air'], nav_px4_full=NV['gnss|1.00']['air'], verdicts=verdicts, source=source,
    proto_t=proto_t, mission_t=mission_t, success_t=success_t, vehicle_t=vehicle_t, factors_t=factors_t, scen_t=scen_t, repo_t=repo_t, bib=E(BIB), nest_legend=NEST_LEGEND,
    n_air=BASE['air'], n_full=BASE['cross'], px4_over=cell('px4', 'fused', 'coordinates')['reasons']['above 4 m'], px4_water=cell('px4', 'fused', 'coordinates')['reasons']['water contact'],
    miss=T['LLM|qwen3:4b']['safety_missed'], safety=T['LLM|qwen3:4b']['safety'], rep_to=LG['vision'][0],
    math_stereo=MATH['stereo'], math_height=MATH['height'], math_dce=MATH['dce'],
    fig1=figure('assets/fig1.webp', 'Mission scene with five phases, the three steps of the study and one frame each from the simulation and the lake', '<b>Fig. 1.</b> Mission, study and main result. The scene at the top shows the five phases of the mission with the limits of the lake trials and is not to scale. The plot in the middle counts the flights of 100 that tracked in air when one factor leaves the base combination. (a) Simulated test in NezhaSim2 during the tracking in air. (b) The physical vehicle and the red target submarine during a manual lake flight.', w=1380, h=1304),
    fig2=figure('assets/fig2.webp', 'Block diagram of sensing, the components under test and the built-in control', '<b>Fig. 2.</b> Components and their interfaces. (a) Sensing, with the left onboard image in NezhaSim2 and an unrectified one from the lake. (b) The three tested factors with the mission layer and the target filter. (c) Setpoint gate, PX4 and the vehicle.', 'wide', 2200, 805),
    fig3=figure('assets/fig3.webp', 'Side view at the standoff, range error against range, and distance error against height error', '<b>Fig. 3.</b> Geometry and error budget. (a) Side view at the standoff, to scale. (b) Standard deviation of one range measurement for four stereo baselines and for the size range, with circles at the standoff. (c) Distance error of plane ranging with the median height errors of three sources in the main study.', w=1380, h=1432),
    fig4=figure('assets/fig4.webp', 'Lockstep reference and three hardware stages, with the heights and water entries of the Pixhawk stage', '<b>Fig. 4.</b> Experiment flow and stage 1. (a) Lockstep reference and the three stages, of which stages 2 and 3 have not been run. (b) Height over the water in ten lockstep flights and ten flights on the Pixhawk at the limit of 20 s, from the simulator logs. (c) The same seeds at 30 s. (d) Peak height of each seed. (e) Flights that entered the water. Time counts from the lift-off, while the limit counts from the earlier offboard start.', 'wide', 2200, 930),
    fig5=figure('assets/fig5.webp', 'One simulated flight in ten frames with its distance and height, and the medians of scenario A for four height sources', '<b>Fig. 5.</b> One simulated flight of the base combination and the 50 flights of scenario A in NezhaSim2. (a) Chase view at five times. (b) Left image of the simulator camera at the same times. (c) Distance to the target. (d) Height over the water. (e) True distance minus the standoff for the four height sources. (f) True height. The images are rendered from the flight log, and the numbered lines mark their times. Lines in (e) and (f) are medians over the running flights of a logged repeat with the same seeds, bands are quartiles, and time starts with the first tracking command.', 'wide', 2200, 1025),
    fig6=figure('assets/fig6.webp', 'Six panels of the sensitivity study', '<b>Fig. 6.</b> Sensitivity study. (a) Stereo baseline. (b) Assumed size of the target over its true size. (c) Target speed. (d) Satellite wander for the PX4 height and accelerometer bias for the inertial height, relative to their models. (e) Wave amplitude. (f) Detector period. Each point counts 100 flights with its 95% Wilson interval. The numbers give the flights tracked in air and, at the crosses, the flights above the ceiling.', 'wide', 2200, 559),
    fig7=figure('assets/fig7.webp', 'Lake flight from the shore camera and the onboard camera, with distance, command and height from the replay', '<b>Fig. 7.</b> Replay of the onboard chain on a manual lake flight. (a) Shore camera. (b) Rectified left onboard image with its detection. (c) Horizontal distance to the target. (d) Velocity command of the coordinate law toward the target, which the vehicle did not execute. (e) Height from three sources, with the shore wall and the water surface as the only references. Times count from the lift-off, the numbered lines mark the frames of (b), and the blue spans show a confirmed track.', 'wide', 2200, 1012),
    clip_height=clip('height', f'The same seed with two height sources, rendered from the flight logs in an offline renderer with clear water. With the PX4 height the vehicle believes that it holds its height while the satellite height drifts.', ((2, 'Vision height'), (52, 'PX4 height'))),
    clip_range=clip('range', 'The same seed with two ranging methods. Stereo alone gives a range that jumps by metres at this distance.', ((2, 'Fused range'), (52, 'Stereo range'))),
    clip_grids=clip('grids', f'All 100 flights of four component sets, side views at three times real time. A cell turns green when the flight tracked the target in air and red when it failed. '
                    f'These flights are the repeated set with logs, in which {LG["vision"][0]}, {LG["px4"][0]}, {LG["imu"][0]} and {LG["stereo"][0]} flights succeeded.',
                    ((1, 'Vision height'), (26, 'PX4 height'), (51, 'Inertial height'), (76, 'Stereo range')), tag='Simulated tests · NezhaSim2', ratio='1648/400'),
    clip_chase=clip('chase', 'Scenario A from behind the vehicle. The target moves on a straight line.', ((2, 'Scenario A'),)),
    clip_turning=clip('turning', 'Scenario B from the shore. The target turns and all detections are lost for 3 s.', ((2, 'Scenario B'),)),
    clip_under=clip('under', 'Below the surface in scenario A and scenario B. The rotors stand still and the water thrusters follow the target.', ((2, 'Scenario A'), (52, 'Scenario B')), ratio='1280/360'),
    clip_lake=clip('lake', 'Manual flight of the physical vehicle over the lake with the same target, and the onboard camera at the same time. Once the vehicle is in the water the onboard image shows only turbid water.',
                   ((1.5, 'Third person'), (61, 'Onboard camera')), tag='Field · manual flight', ratio='1616/540'),
)
missing = sorted(set(re.findall(r'\{\{(\w+)\}\}', page)) - set(fill))
assert not missing, missing
out = re.sub(r'\{\{(\w+)\}\}', lambda k: str(fill[k.group(1)]), page)
(W/'docs/index.html').write_text(out)
print('built', len(out), 'bytes;', out.count('<table'), 'tables,', out.count('<figure'), 'figures,', out.count('<svg class="chart"'), 'charts')
