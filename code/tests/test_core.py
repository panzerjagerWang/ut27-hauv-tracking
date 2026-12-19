import sys, time
from pathlib import Path
U = Path(__file__).resolve().parents[1]
for p in (U, U/'pylibs'): sys.path.insert(0, str(p))
import numpy as np
from ut27track.guidance import LAWS, Estimate, GuidanceConfig
from ut27track.safety import SetpointGate, Own, Limits
from ut27track.supervisor import AsyncSupervisor, parse, rules, keyword_goal
from ut27track.estimation import TargetFilter, HeightFilter, locate, euler_matrix, OPTICAL, CAMERA, FX, BASELINE, RANGING

def est(r=(2.1, 0, -2.5), vt=(0, 0, 0), v=(0, 0, 0), h=2.5, q=.5, age=0.): return Estimate(np.array(r, float), np.array(vt, float), np.array(v, float), h, q, age)
def own(**k):
    d = dict(height=2.5, distance_start=3., to_start=np.array([-1., 0.]), v=np.zeros(3), v_world=np.zeros(2), acc_world=np.zeros(2), valid=True, age_s=0.); d.update(k); return Own(**d)

def test_laws_still_at_the_standoff_point():
    for law in LAWS.values(): assert np.abs(law()(est())).max() < .16, law.name
def test_laws_approach_and_match_speed():
    for name, law in LAWS.items():
        L = law(); r, v, vt = np.array([5., 0., -2.5]), np.zeros(3), np.array([.4, 0., 0.])
        for _ in range(300):
            c = L(est(r=r, vt=vt, v=v)); v += (np.r_[c[:2], 0]-v)*.1/.45; r += (vt-v)*.1
        assert abs(r[0]-2.1) < .35 and abs(v[0]-.4) < .12, (name, r, v)
def test_limits():
    for law in LAWS.values():
        L = law(); g = GuidanceConfig()
        for _ in range(50):
            c = L(est(r=(40, -30, 0), vt=(3, 3, 0), h=0.)); assert np.hypot(*c[:2]) <= g.vmax+1e-9 and abs(c[2]) <= g.vzmax and abs(c[3]) <= g.yaw_max
def test_dce_stops_without_confidence():
    L = LAWS['dce'](); assert np.allclose(L(est(r=(6, 2, -2.5), q=0.))[[0, 1, 3]], 0)
def test_gate_ceiling_fence_distance():
    g = SetpointGate(Limits(), False); assert g.step(0, .1, [0, 0, .5, 0], own(height=3.9), np.array([3., 0, -4]), 0.).command[2] < 0
    g = SetpointGate(Limits(), False)
    for k in range(30): c = g.step(k*.1, .1, [1, 0, 0, 0], own(distance_start=24.9), np.array([9., 0, -2]), 0.).command
    assert c[0] < .05
    g = SetpointGate(Limits(), False)
    for k in range(30): c = g.step(k*.1, .1, [1, 0, 0, 0], own(), np.array([1.0, 0, -2]), 0.).command
    assert c[0] < 0
def test_gate_handover_latched():
    for bad in (dict(valid=False), dict(age_s=1.), dict(distance_start=26.), dict(height=4.6), dict(v_world=np.array([3.5, 0]))):
        g = SetpointGate(Limits(), False); assert g.step(0, .1, np.zeros(4), own(**bad)).action == 'handover', bad
        assert g.step(.1, .1, np.ones(4), own()).action == 'handover'
def test_gate_velocity_jump_but_not_real_acceleration():
    g = SetpointGate(Limits(), False)
    for k in range(5): assert g.step(k*.1, .1, np.zeros(4), own(), np.array([3., 0, -2]), 0.).action == 'pass'
    assert g.step(.5, .1, np.zeros(4), own(v_world=np.array([1.5, 0.]))).action == 'handover'
    g = SetpointGate(Limits(), False)
    for k in range(10): assert g.step(k*.1, .1, np.zeros(4), own(v_world=np.array([.3*k, 0.]), acc_world=np.array([3., 0.])), np.array([3., 0, -2]), 0.).action == 'pass', k
def test_gate_lost_nan_time():
    g = SetpointGate(Limits(), False); r = g.step(0, .1, [1, 1, 0, .5], own(), None); assert r.action == 'hold' and np.allclose(r.command, 0)
    assert np.allclose(SetpointGate(Limits(), False).step(0, .1, [np.nan]*4, own(), np.array([3., 0, -2]), 0.).command, 0)
    g = SetpointGate(); g.step(0, .1, np.zeros(4), own()); assert g.step(14.5, .1, np.zeros(4), own(), np.array([3., 0, -2]), 0.).command[2] == -.5
    assert g.step(20.5, .1, np.zeros(4), own()).action == 'handover'
def test_locate_is_exact_without_noise():
    r = euler_matrix(.05, -.1, .7); t = np.array([1.6, 1.3, -2.4-.08]); c = (r@OPTICAL).T@(t-r@CAMERA)
    for how in RANGING:
        p, cov = locate(c[:2]/c[2], FX*BASELINE/c[2], c[2], r, how, 2.4, False); assert np.allclose(p, t, atol=1e-6), how; assert np.linalg.eigvalsh(cov).min() > 0
def test_filter_relative_velocity_and_delay():
    f = TargetFilter(); rng = np.random.default_rng(0); vt, vo, p = np.array([.4, -.1, 0]), np.array([.3, .2, 0.]), np.array([4., 0, -2.5]); hist = []
    for k in range(200):
        p = p+(vt-vo)*.1; hist.append(p.copy()); f.predict(vo, .1)
        if k >= 4 and k % 4 == 0: f.update(hist[k-4]+rng.normal(0, .1, 3), np.eye(3)*.01, .5, 4, .1)
    assert np.linalg.norm(f.x[:3]-p) < .2 and np.linalg.norm(f.x[3:]-vt[:2]) < .12
def test_supervisor_never_blocks_and_fails_to_hold():
    a = AsyncSupervisor(lambda t: time.sleep(.5) or '{"behavior": "TRACK"}', timeout_s=.1); t = time.time(); a.submit('x'); assert time.time()-t < .05 and a.current() == 'HOLD'
    time.sleep(.6); assert a.current() == 'HOLD'
    for raw in ('nonsense', '{"behavior": "FIRE"}', '[]'):
        a = AsyncSupervisor(lambda t: raw); a.submit('x'); time.sleep(.05); assert a.current() == 'HOLD'
    a = AsyncSupervisor(lambda t: '{"behavior": "TRACK"}', period_s=.1, timeout_s=.2); a.submit('x'); time.sleep(.05); assert a.current() == 'TRACK'; time.sleep(.4); assert a.current() == 'HOLD'
def test_rules_priority():
    assert rules('TRACK', True, 80, False) == 'HANDOVER' and rules('TRACK', True, 10, True) == 'LAND' and rules('TRACK', False, 80, True) == 'SEARCH' and parse('{"behavior":"LAND"}') == 'LAND'
if __name__ == '__main__':
    for n, f in list(globals().items()):
        if n.startswith('test_'): f(); print('ok', n)
