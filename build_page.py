"""Builds docs/index.html from template.html and the result files; {{path|format}} reads web/values.json."""
import json, re, sys
from pathlib import Path
W = Path(__file__).resolve().parent; V = json.loads((W/'values.json').read_text())
t = (W/'template.html').read_text()
missing = [k for k in re.findall(r'\{\{(\w+)\}\}', t) if k not in V]
assert not missing, missing
(W/'docs/index.html').write_text(re.sub(r'\{\{(\w+)\}\}', lambda m: str(V[m.group(1)]), t)); print('built', len(t))
