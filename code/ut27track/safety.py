"""Setpoint gate between every source of motion and PX4. Pure numpy, no ROS, no learned part.

It has the last word over the guidance and the supervisor. It only ever reduces motion or ends OFFBOARD:
  pass      the command, limited
  hold      zero horizontal velocity and yaw rate, height hold
  land      vertical descent at land_speed
  handover  stop commanding and ask PX4 for Stabilized, so the pilot flies (latched)
It never arms, never selects OFFBOARD, and never sends a motor command.

This gate covers velocity setpoints for the PX4 controllers. The forced motor stops for tilt and impact stay in
HAUV_common_deploy/hauv_common/safety.py, which runs beside it on the vehicle.
"""
from collections import deque
from dataclasses import dataclass, field
import numpy as np


@dataclass(frozen=True)
class Limits:
    ceiling_m: float = 4.
    ceiling_margin_m: float = .3
    floor_m: float = 1.2              # no tracking descent below this height over the water
    fence_m: float = 25.
    fence_slow_m: float = 20.
    min_distance_m: float = 1.2       # horizontal distance to the target
    vmax: float = 1.
    vzmax: float = .5
    yaw_max: float = .6
    accel_max: float = 1.             # m/s^2, slew of the horizontal setpoint
    lost_hold_s: float = 2.           # age of the target estimate at which the pursuit stops
    stale_s: float = .5               # own state older than this
    speed_max: float = 3.             # own estimated speed that cannot come from a 1 m/s setpoint
    jump_ms: float = 1.               # estimator velocity change not seen by the IMU
    jump_window_s: float = .5
    land_speed: float = .5
    air_land_s: float = 14.           # time in OFFBOARD in air after which the gate lands (field rule)
    air_end_s: float = 20.            # ... and after which it hands over
    air_reserve_s: float = 3.5        # the descent starts early enough to touch down this long before air_end_s


@dataclass
class Own:
    height: float
    distance_start: float             # horizontal, from the point where OFFBOARD began
    to_start: np.ndarray              # unit vector to that point, yaw frame
    v: np.ndarray                     # estimated velocity, yaw frame
    v_world: np.ndarray               # estimated horizontal velocity, world
    acc_world: np.ndarray             # horizontal IMU acceleration rotated to world
    valid: bool                       # PX4 xy, z, vxy and vz valid flags all set
    age_s: float


@dataclass
class Gate:
    command: np.ndarray
    action: str = 'pass'
    reasons: list = field(default_factory=list)


class SetpointGate:
    def __init__(self, limits=Limits(), field_time_limit=True):
        self.lim, self.field_time_limit = limits, field_time_limit
        self.reset()

    def reset(self):
        self.last = np.zeros(4)
        self.window = deque()
        self.latched = None
        self.start = None
        self.descending = False

    def velocity_jump(self, now, own):
        """Largest change of the estimated velocity over the window that the IMU did not measure."""
        previous = self.window[-1] if self.window else None
        integral = np.zeros(2) if previous is None else previous[2]+np.asarray(own.acc_world, float)*(now-previous[0])
        self.window.append((now, np.array(own.v_world, float), integral))
        while now-self.window[0][0] > self.lim.jump_window_s:
            self.window.popleft()
        t0, v0, i0 = self.window[0]
        return float(np.linalg.norm((self.window[-1][1]-v0)-(integral-i0)))

    def step(self, now, dt, command, own, target=None, target_age=np.inf, behavior='TRACK'):
        """command: [vx, vy, vz, yaw rate]; target: relative position or None; behavior: current supervisor choice."""
        lim = self.lim
        if self.start is None:
            self.start = now
        jump = self.velocity_jump(now, own)
        if self.latched:
            return Gate(np.zeros(4), 'handover', [self.latched])
        command = np.asarray(command, dtype=float)
        for bad, reason in [(not own.valid, 'PX4 estimate not valid'), (own.age_s > lim.stale_s, 'own state stale'),
                            (float(np.linalg.norm(own.v_world)) > lim.speed_max, 'estimated speed not plausible'),
                            (jump > lim.jump_ms, 'velocity estimate jumped'),
                            (own.distance_start > lim.fence_m, 'outside the fence'),
                            (own.height > lim.ceiling_m+.5, 'above the ceiling'),
                            (self.field_time_limit and now-self.start > lim.air_end_s, 'time in air'),
                            (behavior == 'HANDOVER', 'supervisor handover')]:
            if bad:
                self.latched = reason
                return Gate(np.zeros(4), 'handover', [reason])
        reasons, action = [], 'pass'
        if not np.isfinite(command).all():
            command, action = np.zeros(4), 'hold'
            reasons.append('command not finite')
        c = command.copy()
        left = lim.air_end_s-(now-self.start)
        if self.field_time_limit and (now-self.start > lim.air_land_s or left < max(0., own.height)/lim.land_speed+lim.air_reserve_s):
            self.descending = True
        landing = behavior == 'LAND' or self.descending
        if landing:
            c, action = np.array([0., 0., -lim.land_speed, 0.]), 'land'
            reasons.append('landing')
        elif behavior == 'TRACK' and (target is None or target_age > lim.lost_hold_s):
            c[[0, 1, 3]], action = 0., 'hold'
            reasons.append('target lost')
        speed = float(np.hypot(c[0], c[1]))
        if speed > lim.vmax:
            c[:2] *= lim.vmax/speed
            reasons.append('speed')
        if not landing and target is not None and np.isfinite(target_age) and target_age < 10.:
            distance = float(np.hypot(target[0], target[1]))
            toward = np.asarray(target[:2], float)/max(distance, 1e-3)
            closing = float(c[:2]@toward)
            allowed = np.clip(.8*(distance-lim.min_distance_m), -.5, lim.vmax)
            if closing > allowed:
                c[:2] += (allowed-closing)*toward
                reasons.append('minimum distance')
        if own.distance_start > lim.fence_slow_m:
            outward = -float(c[:2]@own.to_start)
            allowed = lim.vmax*(lim.fence_m-own.distance_start)/(lim.fence_m-lim.fence_slow_m)*.5
            if outward > allowed:
                c[:2] += (outward-allowed)*own.to_start
                reasons.append('fence')
        c[3] = np.clip(c[3], -lim.yaw_max, lim.yaw_max)
        change = c[:2]-self.last[:2]
        step = float(np.hypot(*change))
        if step > lim.accel_max*dt:
            c[:2] = self.last[:2]+change*lim.accel_max*dt/step
        c[2] = np.clip(c[2], -lim.vzmax, lim.vzmax)
        up = float(np.clip(.8*(lim.ceiling_m-lim.ceiling_margin_m-own.height), -lim.vzmax, lim.vzmax))
        if c[2] > up:
            c[2] = up
            reasons.append('ceiling')
        if not landing:
            down = float(np.clip(.8*(lim.floor_m-own.height), -lim.vzmax, lim.vzmax))
            if c[2] < down:
                c[2] = down
                reasons.append('floor')
        self.last = c.copy()
        return Gate(c, action, reasons)
