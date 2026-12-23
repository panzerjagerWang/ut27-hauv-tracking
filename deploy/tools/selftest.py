"""Load the detector and the language model on this machine, time them and record the result in logs/."""
import argparse, json, sys, time
from pathlib import Path
R = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(R))
import numpy as np
p = argparse.ArgumentParser(); p.add_argument('--model', default='qwen3:4b'); p.add_argument('--endpoint', default='http://127.0.0.1:11434'); a = p.parse_args()
out, ok = {'time': time.strftime('%F %T')}, True
try:
    import torch
    from osprey2.perception.stereo_head import StereoHead, MonoRange
    device = 'cuda' if torch.cuda.is_available() else 'cpu'
    head = StereoHead(str(R/'weights/detector.pt'), device=device, mono=MonoRange())
    frame = np.full((492, 768, 3), 90, np.uint8); times = []
    for _ in range(8): t = time.perf_counter(); head.detect(frame, frame); times.append(time.perf_counter()-t)
    out['detector'] = {'device': device, 'torch': torch.__version__, 'ms_median': round(1000*float(np.median(times[2:])), 1)}
except Exception as e: ok, out['detector'] = False, f'{type(e).__name__}: {e}'
from ut27track.supervisor import LanguageModel, parse
cases, rows = [('Follow the submarine under water.', 'DIVE'), ('先别追了，停在那儿等我。', 'HOLD'), ('跟踪那艘红色潜艇。', 'TRACK'), ('I will fly it myself from here.', 'HANDOVER')], []
m = LanguageModel(a.endpoint, a.model, timeout_s=60., goal_only=True)
for text, want in cases:
    t = time.perf_counter()
    try: got = parse(m('INSTRUCTION: '+text))
    except Exception as e: got = f'{type(e).__name__}: {e}'
    rows.append({'text': text, 'want': want, 'got': got, 's': round(time.perf_counter()-t, 2)})
out['language_model'] = {'model': a.model, 'runtime': m.runtime, 'endpoint': a.endpoint, 'cases': rows}; llm = all(r['got'] == r['want'] for r in rows)
if not llm: print('WARNING the language model is not usable; menu goals work without it')
(R/'logs').mkdir(exist_ok=True); (R/f"logs/selftest_{time.strftime('%Y%m%d_%H%M%S')}.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
print(json.dumps(out, ensure_ascii=False, indent=1)); sys.exit(0 if ok else 1)
