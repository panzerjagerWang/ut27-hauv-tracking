"""Pilot logic with a synthetic vehicle: PX4 is a first-order velocity loop, the target floats ahead of the shore."""
import sys
from pathlib import Path
U = Path(__file__).resolve().parents[1]
for p in (U, U/'pylibs'): sys.path.insert(0, str(p))
import numpy as np
from ut27track.pilot import Pilot, PilotConfig, Senses, DT
from ut27track.estimation import OPTICAL, CAMERA, euler_matrix


class World:
    def __init__(self, target=(5., .5, -.08), **k):
        self.p, self.v, self.yaw = np.array([0., 0., .6]), np.zeros(3), 0.
        self.t, self.armed, self.offboard, self.valid = 0., False, False, True
        self.target, self.pilot, self.drift, self.glitch, self.see = np.array(target), Pilot(PilotConfig(**k)), 0., 0., True
        self.frames, self.log, self.ever_requested, self.battery, self.k = [], [], 0, 90., 0

    def run(self, seconds):
        for _ in range(int(seconds/DT)):
            self.k += 1; self.t += DT
            r = euler_matrix(0., 0., self.yaw); det = []
            if self.k % 4 == 0:
                q = (r@OPTICAL).T@(self.target-self.p-r@CAMERA)
                if self.see and q[2] > .3 and abs(q[0]/q[2]) < 1.27 and abs(q[1]/q[2]) < .81: self.frames.append((self.k, q))
            while self.frames and self.frames[0][0] <= self.k-4: det.append((.4, [(self.frames.pop(0)[1], .6)]))
            v = self.v+np.array([self.glitch, 0., 0.])
            s = Senses(self.t, self.armed, self.offboard, self.p+[0, 0, self.drift], v, r, getattr(self, 'a', np.zeros(3)), self.valid, 0., max(0., -self.p[2]), self.battery, det)
            o = self.pilot.step(s); self.log.append((self.t, o, self.p.copy()))
            if o.request_offboard: self.ever_requested += 1; self.offboard = True
            if o.motor_stop: self.armed = False
            flying = self.armed and self.offboard and o.velocity is not None
            if o.water_action is not None:
                w = o.water_action*Pilot.SCALE; c, n = np.cos(self.yaw), np.sin(self.yaw); u, rate = np.array([c*w[0], n*w[0], w[2]]), w[3]
            else: u, rate = (o.velocity, o.yaw_rate) if flying else (np.zeros(3), 0.)
            self.a = (u-self.v)/.45; self.v = self.v+self.a*DT; self.p = self.p+self.v*DT; self.yaw += rate*DT
        return self.log[-1][1]
    def phases(self): return [e['phase'] for e in self.pilot.events]


def test_never_acts_before_the_pilot_arms():
    w = World(); w.run(30.); assert w.ever_requested == 0 and w.phases() == [] and np.allclose(w.p, [0, 0, .6])
def test_full_field_mission():
    w = World(); w.run(1.); w.armed = True; w.run(60.)
    assert w.phases() == ['TAKEOFF', 'MISSION', 'WATER', 'AFLOAT', 'RELEASED'] and not w.armed, w.phases()
    air = [p[2] for _, o, p in w.log if o.phase in ('TAKEOFF', 'MISSION')]; assert max(air) < 3.2 and len(air)*DT < 20.
def test_manual_offboard_option():
    w = World(auto_offboard=False); w.armed = True; w.run(10.); assert w.ever_requested == 0; w.offboard = True; w.run(1.); assert w.phases() == ['TAKEOFF']
def test_takeover_is_final():
    w = World(); w.armed = True; w.run(8.); assert 'MISSION' in w.phases() or 'TAKEOFF' in w.phases(); w.offboard = False; o = w.run(5.)
    assert w.phases()[-1] == 'RELEASED' and o.velocity is None and w.ever_requested == 1 and not o.motor_stop
def test_no_target_lands_within_the_air_budget():
    w = World(); w.see = False; w.armed = True; w.run(40.); t = [x for x, o, p in w.log if o.phase in ('TAKEOFF', 'MISSION')]
    assert t[-1]-t[0] < 20.1 and not w.armed and w.p[2] < .1
def test_height_drift_of_px4_does_not_move_the_ceiling():
    w = World(); w.armed = True
    for _ in range(150): w.drift -= .02; w.run(.1)
    assert max(p[2] for _, _, p in w.log) < 4.
def test_motor_stop_on_estimator_faults():
    for fault in ('valid', 'glitch', 'fence'):
        w = World(); w.armed = True; w.run(9.); assert w.armed
        if fault == 'valid': w.valid = False
        elif fault == 'glitch': w.glitch = 2.
        else: w.p[0] += 30.
        w.run(.5); assert 'KILL' in w.phases() and not w.armed, (fault, w.phases())
def test_low_battery_and_stop_land():
    w = World(goal='TRACK'); w.armed = True; w.run(9.); w.battery = 20.; w.run(12.); assert not w.armed and w.p[2] < .1
    w = World(goal='TRACK'); w.armed = True; w.run(9.); w.pilot.stop = True; w.run(12.); assert not w.armed and w.phases()[-1] == 'RELEASED' and 'KILL' not in w.phases(), w.phases()
def test_hold_goal_hovers_then_lands():
    w = World(goal='HOLD'); w.armed = True; w.run(40.); assert np.hypot(*w.p[:2]) < .5 and not w.armed
if __name__ == '__main__':
    for n, f in list(globals().items()):
        if n.startswith('test_'): f(); print('ok', n)
def test_rotors_idle_only_under_water():
    w = World(); w.run(1.); w.armed = True; w.run(60.)
    idle = [(p[2], o) for _, o, p in w.log if o.rotors_idle]
    assert idle and max(z for z, _ in idle) < 0. and all(o.velocity is None and o.water_action is not None for _, o in idle)
def test_depth_spike_in_air_keeps_the_rotors():
    w = World(); w.run(1.); w.armed = True; w.run(9.)
    s = Senses(w.t+DT, True, True, w.p, w.v, euler_matrix(0., 0., w.yaw), np.zeros(3), True, 0., .5, 90., [])
    for _ in range(3): o = w.pilot.step(s); assert not o.rotors_idle and o.velocity is not None
def test_descent_starts_early_when_high():
    from ut27track.safety import SetpointGate, Own
    for h in (1., 3., 4.2):
        g = SetpointGate(); o = lambda: Own(h, 0., np.zeros(2), np.zeros(3), np.zeros(2), np.zeros(2), True, 0.)
        t = next(.1*k for k in range(300) if g.step(.1*k, .1, np.zeros(4), o(), None, np.inf, 'SEARCH').action == 'land')
        assert t <= 14.11 and t+h/.5 <= 18.
def test_silent_depth_gauge_under_water():
    w = World(); w.run(1.); w.armed = True
    while 'WATER' not in w.phases() and w.t < 40.: w.run(.1)
    w.run(1.); s = Senses(w.t+DT, True, True, w.p, w.v, euler_matrix(0., 0., w.yaw), np.zeros(3), True, 0., None, 90., [])
    assert w.pilot.step(s).rotors_idle
def test_touchdown_without_a_wet_gauge():
    w = World(target=(30., 0., -.08)); w.run(1.); w.armed = True        # no target in view: the height is integrated only
    w.pilot.perceive_depth = None; run = w.pilot.step
    def dry(s): s.depth = 0.; return run(s)
    w.pilot.step = dry; w.run(40.)
    h = [p[2] for _, o, p in w.log if o.rotors_idle or o.motor_stop]
    assert min(e['height'] for e in w.pilot.events) > -.5 and h and max(h) < .3, (h[:3], w.pilot.events)
def test_false_detections_do_not_move_the_height():
    w = World(); w.run(1.); w.armed = True; rng = np.random.default_rng(1); step = w.pilot.step
    def noisy(s):
        if w.k % 12 == 0: z = rng.uniform(2., 12.); s.detections.append((.4, [(np.array([rng.uniform(-1., 1.)*z, rng.uniform(-.6, .6)*z, z]), .4)]))
        return step(s)
    w.pilot.step = noisy; err = []
    for _ in range(140):
        w.run(.1)
        if w.pilot.phase in ('TAKEOFF', 'MISSION') and w.pilot.wet_at is None: err.append(abs(w.pilot.height.h-w.p[2]))
    assert max(err) < .6 and max(p[2] for _, _, p in w.log) < 3.3, (max(err), max(p[2] for _, _, p in w.log))
def test_px4_height_holds_the_climb_back():
    w = World(); w.run(1.); w.armed = True; w.see = False; step = w.pilot.step
    def low(s): s.accel_world = np.zeros(3); return step(s)                 # the integrated height stays at the start
    w.pilot.step = low; w.run(13.)
    assert max(p[2] for _, _, p in w.log) < 4., max(p[2] for _, _, p in w.log)
def test_afloat_with_a_dry_gauge_and_a_height_error():
    w = World(target=(30., 0., -.08)); w.run(1.); w.armed = True; step = w.pilot.step; w.low = 9.
    def floating(s):                                  # the hull rests on the water, the gauge stays dry, the height reads .8 m too high
        s.depth = 0.; w.low = min(w.low, w.p[2])
        if w.p[2] < .05: w.p[2], w.v[2], s.velocity = .05, 0., np.array([*s.velocity[:2], 0.])
        if w.pilot.phase == 'MISSION' and not getattr(w, 'off', False): w.off = True; w.pilot.height.x[0] += .8
        return step(s)
    w.pilot.step = floating; w.run(40.); stop = [(t, o.phase) for t, o, _ in w.log if o.motor_stop or o.rotors_idle][:1]
    assert 'above the ceiling' not in str(w.pilot.events) and 'WATER' in w.phases(), (stop, w.pilot.events)
def test_landing_back_on_the_shore_keeps_the_thrusters_off():
    w = World(target=(30., 0., -.08)); w.run(1.); w.armed = True; step = w.pilot.step
    def shore(s):
        s.depth = 0.
        if w.p[2] < .6: w.p[2], w.v[2], s.velocity = .6, 0., np.array([*s.velocity[:2], 0.])
        if w.p[2] > 1.5: w.pilot.stop = True
        return step(s)
    w.pilot.step = shore; w.run(40.)
    assert not w.armed and all(o.water_action is None or not np.any(o.water_action) for _, o, _ in w.log), w.pilot.events
