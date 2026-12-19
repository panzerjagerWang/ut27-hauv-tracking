"""Onboard mission logic without any IO: the same estimators, guidance law, rule table and setpoint gate as the simulation.

Field procedure (user, 2026-12-17): the vehicle stands on the shore with its nose to the water and the red submarine waits in the
water. The safety pilot arms. The program then selects OFFBOARD by itself, climbs, flies ahead and follows the submarine.

Phases
  WAIT      zero-velocity setpoints are streamed so that PX4 accepts OFFBOARD. Once armed for arm_delay_s, OFFBOARD is
            requested (auto_offboard), at most max_requests times. The program never arms.
  TAKEOFF   straight up at .5 m/s to takeoff_m over the water
  MISSION   SEARCH, TRACK, DIVE, HOLD or LAND from the rule table; the language model only supplies the goal
  WATER     tracking under water for water_s, then thrusters at zero
  AFLOAT    mission over on the water: motors stopped (forced disarm, the vehicle floats)
  KILL      forced disarm until PX4 reports disarmed: fence, ceiling, abnormal displacement, time in air
  RELEASED  the pilot left OFFBOARD or took over: nothing is sent any more, OFFBOARD is not requested again
"""
import math
from dataclasses import dataclass, field
import numpy as np
from ut27track.estimation import OPTICAL, TargetFilter, HeightFilter, locate
from ut27track.guidance import LAWS, GuidanceConfig, Estimate, saturate
from ut27track.safety import SetpointGate, Own, Limits
from ut27track.supervisor import rules

DT = .1
LOST_S, COAST_S = 4., 10.
HEIGHT_GATE = 6.6       # 99 % of the correct measurements
MOTOR_STOP = ('outside the fence', 'above the ceiling', 'time in air', 'velocity estimate jumped', 'estimated speed not plausible',
              'PX4 estimate not valid', 'own state stale')


@dataclass(frozen=True)
class PilotConfig:
    law: str = 'coordinates'
    ranging: str = 'mono'
    height: str = 'vision'
    launch_height_m: float = .6       # vehicle centre over the water on the shore, measured before the trial
    takeoff_m: float = 2.2
    cruise_m: float = 2.5
    arm_delay_s: float = 3.
    auto_offboard: bool = True
    max_requests: int = 3
    water_s: float = 15.
    goal: str = 'DIVE'                # menu goal, replaced by the goal the language model reads from the instruction
    dive_after_s: float = 6.          # tracking time in air before the entry; the field limit of 14 s comes first if sooner
    limits: Limits = field(default_factory=lambda: Limits(lost_hold_s=LOST_S))


@dataclass
class Senses:
    now: float
    armed: bool
    offboard: bool
    position: np.ndarray              # PX4 local, ENU
    velocity: np.ndarray
    rotation: np.ndarray              # body (forward, left, up) to ENU
    accel_world: np.ndarray           # mean IMU acceleration since the last step, gravity removed, ENU
    valid: bool
    age_s: float
    depth: float = None               # MS5837, positive down; None when the sensor is silent
    battery_pct: float = 100.
    detections: list = field(default_factory=list)      # (lag s, [(position in the left optical frame, confidence)])


@dataclass
class Output:
    velocity: np.ndarray = None       # ENU setpoint, None sends nothing
    yaw_rate: float = 0.              # about up
    water_action: np.ndarray = None   # normalised forward, left, up, yaw request for the thrusters; None sets them to zero
    request_offboard: bool = False
    rotors_idle: bool = False         # zero body rate and zero thrust: PX4 stays armed for the thrusters, the rotors idle
    motor_stop: bool = False
    phase: str = 'WAIT'
    behavior: str = 'HOLD'
    note: str = ''


class Pilot:
    SCALE = np.array([1.2, 1.2, .5, .6])
    # Depth readings that switch the medium. On the lake the gauge read .04 to .06 m afloat and -.03 to .015 m in air. The hull
    # floats, so a descending vehicle is on the water above FLOAT_M, and only a dive or a wave reaches WET_M.
    WET_M, FLOAT_M, DRY_M = .12, .035, .02

    def __init__(self, config=PilotConfig()):
        self.c = config
        self.phase, self.goal, self.stop = 'WAIT', config.goal, False
        self.kf, self.height = TargetFilter(), HeightFilter(config.height, config.launch_height_m)
        self.gate, self.law = SetpointGate(config.limits), LAWS[config.law](GuidanceConfig(height_m=config.cruise_m))
        self.poses, self.k, self.events, self.last = [], 0, [], None
        self.armed_at, self.requests, self.requested_at = None, 0, -1e9
        self.start, self.track_at, self.wet_at, self.wet = None, None, None, False
        self.v_model, self.request, self.lift, self.deep, self.dry, self.down, self.held = np.zeros(3), np.zeros(4), 0., 0, 0, 0, 0

    def event(self, now, phase, note):
        self.phase = phase
        self.events.append(dict(t=round(now, 2), phase=phase, note=note, height=round(self.height.h, 2)))

    def perceive(self, s, yaw):
        wet = self.wet
        if s.depth is not None:
            # The entry idles the rotors, so one odd reading of the gauge must not count: .3 s near the surface, 1 s at any height.
            low = self.height.h < 1.
            sinking = self.phase in ('TAKEOFF', 'MISSION') and self.request[2] < -.3 and low
            self.deep = self.deep+1 if s.depth > (self.FLOAT_M if sinking else self.WET_M) else 0
            self.dry = self.dry+1 if s.depth < self.DRY_M and not (self.wet_at is not None and s.now-self.wet_at < 2.) else 0
            wet = self.dry < 5 if self.wet else self.deep >= (5 if low else 10)
        v = np.array(s.velocity, float)
        if self.phase in ('WAIT',):
            self.height = HeightFilter(self.c.height, self.c.launch_height_m)     # rests on the shore
            self.inertial = HeightFilter('imu', self.c.launch_height_m)
        elif wet:
            c, n = math.cos(yaw), math.sin(yaw)
            self.v_model += (np.array([c*self.request[0], n*self.request[0], self.request[2]])-self.v_model)*DT/.8
            v = self.v_model.copy()
            if s.depth is not None: self.height.depth(s.depth)
        else:
            self.height.predict(s.position[2], s.velocity[2], float(s.accel_world[2]), DT, self.height.h)
            self.inertial.predict(s.position[2], s.velocity[2], float(s.accel_world[2]), DT, 0.)
            # A dry hull is not below the surface. Afloat with turning rotors the gauge can stay dry, so two other signs of
            # the touchdown count while a descent is commanded: the PX4 sink rate stays near zero for 1.5 s, or the descent
            # has gone on for 2.5 s after the estimated height reached the surface.
            sinking = self.request[2] < -.3 and self.phase in ('TAKEOFF', 'MISSION')
            self.down = self.down+1 if sinking and self.height.h < 0. else 0 if self.height.h > .3 or not sinking else self.down
            self.held = self.held+1 if sinking and s.velocity[2] > -.12 and self.height.h < 2.5 else 0
            self.height.x[0] = max(0., self.height.x[0])
            wet = self.down >= 25 or self.held >= 15
            if wet: self.height.x[:2] = 0.
            v[2] = self.height.vz
        if wet and not self.wet and self.phase not in ('WAIT', 'RELEASED'):
            self.wet_at = s.now
            self.kf.P[:3, :3] += np.eye(3)*.3**2
            if not (self.kf.ok and self.kf.age < LOST_S):
                self.kf.x[2] = -.9
        self.wet = wet
        self.lift += v[2]*DT
        self.kf.predict(v, DT)
        self.poses.append((s.now, s.rotation, self.height.h, self.lift))
        self.poses = self.poses[-40:]
        for lag, found in s.detections:
            i = int(np.argmin([abs(p[0]-(s.now-lag)) for p in self.poses]))
            _, r_c, h_c, lift_c = self.poses[i]
            steps = len(self.poses)-1-i
            for p, q in found:
                p = np.asarray(p, float)
                if p.shape != (3,) or not np.isfinite(p).all() or p[2] < .3:
                    continue
                ray, z = p[:2]/p[2], float(p[2])
                m, cov = locate(ray, 0., z, r_c, self.c.ranging, h_c, wet)
                if m is None or not self.kf.update(m, cov, float(q), steps, DT):
                    continue
                # Only a detection that agrees with the tracked target may move the height: a single false one shifts it by metres.
                if self.kf.hits >= 2 and not wet and self.phase != 'WAIT' and self.wet_at is None:
                    self.height.target(z, ray, r_c, self.lift-lift_c, HEIGHT_GATE)
        return v

    def water_command(self, e, r_yaw, confirmed, now):
        h = self.height.h
        if confirmed and self.kf.age < COAST_S:
            cmd = self.law(e)
            cmd[2] = np.clip(.6*(r_yaw[2]+.9), -.4, .4) if self.kf.age < 2. else 0.
        else:
            cmd = np.array([.3, 0., np.clip(.6*(-.4-h), -.3, .3), .3*(1. if now % 16. < 8. else -1.)])
        cmd[2] = max(min(cmd[2], .6*(-.25-h)), .6*(-1.5-h))
        return saturate(cmd, self.law.g)

    def air_command(self, behavior, e, r_yaw, confirmed, s):
        up = .8*(self.c.cruise_m-self.height.h)
        if behavior == 'TRACK':
            return self.law(e)
        if behavior == 'DIVE':
            cmd = self.law(e) if confirmed and self.kf.age < COAST_S else np.array([.2, 0., 0., 0.])
            cmd[2] = -.5
            return cmd
        if behavior == 'SEARCH':
            if not self.kf.ok and float(np.hypot(*(s.position-self.start)[:2])) < 10.:
                return np.array([.6, 0., up, 0.])
            if self.kf.ok and self.kf.age < 10.:
                return np.array([0., 0., up, 1.2*math.atan2(r_yaw[1], r_yaw[0])])
            return np.array([0., 0., up, .4*(1. if s.now % 12. < 6. else -1.)])
        if behavior == 'LAND':
            return np.array([0., 0., -.5, 0.])
        return np.array([0., 0., up, 0.])

    def step(self, s):
        yaw = math.atan2(s.rotation[1, 0], s.rotation[0, 0])
        v = self.perceive(s, yaw)
        self.k += 1
        c, n = math.cos(yaw), math.sin(yaw)
        to_yaw = np.array([[c, n, 0.], [-n, c, 0.], [0., 0., 1.]])
        world = lambda cmd: np.array([c*cmd[0]-n*cmd[1], n*cmd[0]+c*cmd[1], cmd[2]])
        # ----- phases that do not fly
        if self.phase == 'RELEASED':
            return Output(phase='RELEASED')
        if self.phase in ('KILL', 'AFLOAT'):
            if not s.armed:
                self.event(s.now, 'RELEASED', 'motors stopped')
                return Output(phase='RELEASED')
            return Output(velocity=np.zeros(3), motor_stop=True, phase=self.phase)
        if self.phase == 'WAIT':
            out = Output(velocity=np.zeros(3), phase='WAIT')
            if self.stop:
                self.event(s.now, 'RELEASED', 'stopped before the flight')
                return Output(phase='RELEASED')
            if not s.armed:
                self.armed_at, self.requests = None, 0
                return out
            self.armed_at = s.now if self.armed_at is None else self.armed_at
            if s.offboard:
                self.start = np.array(s.position, float)
                self.gate.reset()
                self.event(s.now, 'TAKEOFF', 'OFFBOARD active')
            elif self.c.auto_offboard and s.valid and s.age_s < .3 and s.now-self.armed_at > self.c.arm_delay_s \
                    and self.requests < self.c.max_requests and s.now-self.requested_at > 1.:
                self.requests, self.requested_at = self.requests+1, s.now
                out.request_offboard = True
                out.note = f'OFFBOARD requested ({self.requests})'
            return out
        # ----- under OFFBOARD
        if not s.armed or not s.offboard:
            self.event(s.now, 'RELEASED', 'disarmed' if not s.armed else 'the pilot left OFFBOARD')
            return Output(phase='RELEASED')
        confirmed = self.kf.ok and self.kf.hits >= 2
        r_yaw, vt_yaw = to_yaw@self.kf.x[:3], to_yaw@np.r_[self.kf.x[3:], 0.]
        visible = confirmed and self.kf.age < LOST_S
        e = Estimate(r_yaw, vt_yaw, to_yaw@v, self.height.h, self.kf.q, self.kf.age)
        goal = 'LAND' if self.stop else self.goal
        if self.wet and self.wet_at is not None and self.phase in ('MISSION', 'WATER'):
            if self.phase == 'MISSION':
                self.event(s.now, 'WATER', 'in the water')
            if goal != 'DIVE' or s.now-self.wet_at > self.c.water_s:
                self.event(s.now, 'AFLOAT', 'mission over, motors stopped on the water')
                return Output(velocity=np.zeros(3), motor_stop=True, phase='AFLOAT')
            cmd = self.water_command(e, r_yaw, confirmed, s.now)
            self.request = cmd.copy()
            # No velocity setpoint under water: it would keep the rotors at hover thrust, and PX4 loses its position there.
            dry = s.depth is not None and s.depth < self.DRY_M               # the thrusters never turn while the gauge is dry
            return Output(rotors_idle=True, water_action=np.zeros(4) if dry else np.clip(cmd/self.SCALE, -1., 1.), phase='WATER', behavior='DIVE')
        if self.phase == 'WATER':                                  # surfaced again: no second flight
            self.event(s.now, 'AFLOAT', 'at the surface, motors stopped')
            return Output(velocity=np.zeros(3), motor_stop=True, phase='AFLOAT')
        # Early in the flight the inertial height is still good, so the climb ends at the higher of the two heights.
        high = max(self.height.h, self.inertial.h) if self.phase == 'TAKEOFF' else self.height.h
        if self.phase == 'TAKEOFF' and high > self.c.takeoff_m:
            self.event(s.now, 'MISSION', 'take-off height reached')
        if self.phase == 'TAKEOFF':
            behavior, cmd = ('LAND', np.array([0., 0., -.5, 0.])) if self.stop else ('TAKEOFF', np.array([0., 0., .5, 0.]))
        else:
            diving = goal == 'DIVE' and self.track_at is not None and s.now-self.track_at > self.c.dive_after_s
            behavior = rules('DIVE' if diving else 'TRACK' if goal == 'DIVE' else goal, visible, s.battery_pct, s.valid, diving)
            if behavior == 'TRACK' and self.track_at is None:
                self.track_at = s.now
            cmd = self.air_command(behavior, e, r_yaw, confirmed, s)
        back = (self.start-s.position)[:2]
        d0 = float(np.hypot(*back))
        # The fence and the ceiling use the less favourable side of the height uncertainty.
        own = Own(high+min(.5, math.sqrt(max(0., self.height.P[0, 0]))), d0, to_yaw[:2, :2]@(back/max(d0, 1e-3)), to_yaw@v,
                  np.array(s.velocity[:2], float), np.array(s.accel_world[:2], float), s.valid, s.age_s)
        g = self.gate.step(s.now, DT, cmd, own, r_yaw if confirmed else None, self.kf.age, 'SEARCH' if behavior in ('DIVE', 'TAKEOFF') else behavior)
        if g.action == 'handover':
            if g.reasons[0] in MOTOR_STOP:
                self.event(s.now, 'KILL', g.reasons[0])
                return Output(velocity=np.zeros(3), motor_stop=True, phase='KILL', note=g.reasons[0])
            self.event(s.now, 'RELEASED', 'handover: '+g.reasons[0])
            return Output(phase='RELEASED', note='handover')
        command = g.command.copy()
        if behavior == 'DIVE':
            command[2] = -.5
        # A second height without the camera: no climb while the PX4 height since the start is at the ceiling. It may drift, so
        # it only holds the climb back and never stops the motors.
        lim = self.gate.lim
        if command[2] > 0. and self.height.z0 is not None and self.c.launch_height_m+s.position[2]-self.height.z0 > lim.ceiling_m-lim.ceiling_margin_m:
            command[2] = 0.; g.reasons.append('PX4 height at the ceiling')
        self.request = command
        return Output(velocity=world(command), yaw_rate=float(command[3]), phase=self.phase, behavior='LAND' if g.action == 'land' else behavior,
                      note=','.join(g.reasons))
