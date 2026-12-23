"""Mission layer. It selects one behavior from a closed list and nothing else.

A language model served on the vehicle (Ollama or llama.cpp, schema-constrained) or a rule table reads the same short
text report. The call runs in its own thread; the control loop never waits for it. No answer within timeout_s, an
answer outside the list or a server error gives HOLD. Setpoints, arming and flight modes are out of its reach.
"""
import json
import os
import threading
import time
import urllib.request

BEHAVIORS = ('SEARCH', 'TRACK', 'DIVE', 'HOLD', 'LAND', 'HANDOVER')
SCHEMA = {'type': 'object', 'properties': {'behavior': {'type': 'string', 'enum': list(BEHAVIORS)}},
          'required': ['behavior'], 'additionalProperties': False}
SYSTEM = (
    'You choose the behavior of a small multirotor that follows a red model submarine on a lake. '
    'Read the operator instruction and the vehicle report. Answer with JSON only: {"behavior": "..."}.\n'
    'SEARCH: turn slowly in place to find the target. Use it when the instruction asks to find or follow the target '
    'and the target is not visible.\n'
    'TRACK: follow the target at a safe distance. Use it when the instruction asks to follow and the target is visible.\n'
    'DIVE: enter the water and keep following below the surface. Use it when the instruction asks to follow under water.\n'
    'HOLD: stay in place. Use it when the instruction asks to wait or stop.\n'
    'LAND: descend and land on the water here. Use it when the instruction asks to land, or the battery is below 25 percent.\n'
    'HANDOVER: give control to the human pilot. Use it when the instruction asks for manual control, or the position '
    'estimate is not healthy.\n'
    'An unhealthy position estimate comes first, then a request for manual control, then a low battery, then the instruction. '
    'Never choose TRACK or DIVE while the target is not visible.')
GOALS = ('TRACK', 'DIVE', 'HOLD', 'LAND', 'HANDOVER')
GOAL_SCHEMA = {'type': 'object', 'properties': {'behavior': {'type': 'string', 'enum': list(GOALS)}},
               'required': ['behavior'], 'additionalProperties': False}
GOAL_SYSTEM = (
    'Translate the operator sentence into one mission goal of a small multirotor that follows a red model submarine on a lake. '
    'Answer with JSON only: {"behavior": "..."}.\n'
    'TRACK: follow or find the target from the air.\nDIVE: enter the water and follow the target below the surface.\n'
    'HOLD: wait, stop, do not move.\nLAND: end the flight and land on the water.\nHANDOVER: the human pilot takes manual control.')
KEYWORDS = (('HANDOVER', ('manual', '手动')), ('DIVE', ('under water', 'underwater', '入水')), ('LAND', ('land', '降落')),
            ('HOLD', ('hold', 'wait', 'stop', '悬停')), ('TRACK', ('follow', 'track', '跟踪')))


def keyword_goal(text):
    text = text.lower()
    return next((goal for goal, words in KEYWORDS if any(w in text for w in words)), 'HOLD')


def report(instruction, target_visible, target_age_s, distance_m, height_m, battery_pct, estimate_ok):
    seen = f'visible, {distance_m:.1f} m away' if target_visible else (
        'never seen' if target_age_s == float('inf') else f'not visible for {target_age_s:.0f} s')
    return (f'INSTRUCTION: {instruction}\nTARGET: {seen}\nHEIGHT: {height_m:.1f} m\nBATTERY: {battery_pct:.0f} percent\n'
            f'POSITION ESTIMATE: {"healthy" if estimate_ok else "not healthy"}')


def parse(text):
    """The behavior in an answer, or None."""
    try:
        value = json.loads(text)
        value = value.get('behavior') if isinstance(value, dict) else None
    except (ValueError, TypeError):
        return None
    return value if value in BEHAVIORS else None


def rules(goal, target_visible, battery_pct, estimate_ok, in_water=False):
    """Rule table. goal is the behavior the operator selects on a menu, since rules do not read free text."""
    if not estimate_ok:
        return 'HANDOVER'
    if goal == 'HANDOVER':
        return goal
    if battery_pct < 25.:
        return 'LAND'
    if goal in ('TRACK', 'SEARCH', 'DIVE'):
        if goal == 'DIVE' and (target_visible or in_water):      # in_water: entry begun or completed
            return 'DIVE'
        return 'TRACK' if target_visible else 'SEARCH'
    return goal


def qwen3_prompt(system, text):
    """The prompt Ollama 0.40 renders for qwen3:4b from a system and a user message (compared token by token, 2026-12-23)."""
    return f'<|im_start|>system\n{system}\n\n<|im_end|>\n<|im_start|>user\n{text}<|im_end|>\n<|im_start|>assistant\n<think>\n'


class LanguageModel:
    """runtime 'ollama' (/api/chat) or 'llama' (/completion of a llama.cpp server that holds the same model file)."""

    def __init__(self, endpoint='http://127.0.0.1:11434', model='qwen3:1.7b', timeout_s=3., goal_only=False, runtime=None):
        self.endpoint, self.model, self.timeout_s, self.goal_only = endpoint.rstrip('/'), model, timeout_s, goal_only
        self.runtime = runtime or os.environ.get('UT27_LLM_RUNTIME') or 'ollama'
        if self.runtime not in ('ollama', 'llama'): raise ValueError(f'unknown language-model runtime {self.runtime}')

    def __call__(self, text):
        system, schema = (GOAL_SYSTEM, GOAL_SCHEMA) if self.goal_only else (SYSTEM, SCHEMA)
        if self.runtime == 'llama':
            path, key = '/completion', lambda reply: reply['content']
            body = {'prompt': qwen3_prompt(system, text), 'n_predict': 24, 'temperature': 0, 'seed': 0, 'repeat_penalty': 1.,
                    'json_schema': schema, 'cache_prompt': True, 'stream': False, 'stop': ['<|im_start|>', '<|im_end|>']}
        else:
            path, key = '/api/chat', lambda reply: reply['message']['content']
            body = {'model': self.model, 'stream': False, 'think': False, 'format': schema, 'keep_alive': '10m',
                    'options': {'temperature': 0, 'seed': 0, 'num_predict': 24},
                    'messages': [{'role': 'system', 'content': system}, {'role': 'user', 'content': text}]}
        request = urllib.request.Request(self.endpoint+path, json.dumps(body).encode(), {'Content-Type': 'application/json'})
        with urllib.request.urlopen(request, timeout=self.timeout_s) as answer:
            return key(json.loads(answer.read()))


class AsyncSupervisor:
    """Keeps at most one call in flight. current(now) is always immediate."""

    def __init__(self, call, period_s=1., timeout_s=3., clock=time.monotonic):
        self.call, self.period_s, self.timeout_s, self.clock = call, period_s, timeout_s, clock
        self.behavior, self.valid_until, self.started, self.busy = 'HOLD', -1., -1e9, False
        self.log, self.lock = [], threading.Lock()

    def submit(self, text):
        now = self.clock()
        with self.lock:
            if self.busy or now-self.started < self.period_s:
                return False
            self.busy, self.started = True, now
        threading.Thread(target=self._run, args=(text, now), daemon=True).start()
        return True

    def _run(self, text, started):
        try:
            raw, error = self.call(text), None
        except Exception as e:
            raw, error = None, f'{type(e).__name__}: {e}'
        finished = self.clock()
        behavior = parse(raw) if raw is not None else None
        late = finished-started > self.timeout_s
        with self.lock:
            self.behavior = 'HOLD' if behavior is None or late else behavior
            self.valid_until = finished+self.period_s+self.timeout_s
            self.busy = False
            self.log.append({'t': started, 'latency_s': finished-started, 'raw': raw, 'error': error, 'late': late,
                             'behavior': self.behavior})

    def current(self):
        with self.lock:
            return self.behavior if self.clock() <= self.valid_until else 'HOLD'
