"""Deterministic guidance: target estimate -> velocity and yaw-rate setpoint for the PX4 velocity controller.

No learned component. The three laws keep the three state representations of the accepted abstract and share
everything else (height hold, yaw law, limits), so a comparison changes the representation alone.

Yaw frame: x forward, y left, z up, origin at the vehicle. Commands are [vx, vy, vz, yaw_rate] in m/s and rad/s.
"""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class GuidanceConfig:
    standoff_m: float = 2.1       # horizontal distance to the target: the 50 deg camera axis meets the water there
    height_m: float = 2.5         # height above the water
    kp: float = .6                # 1/s, position error to velocity
    kz: float = .8
    kyaw: float = 1.2
    vmax: float = 1.              # m/s, horizontal
    vzmax: float = .5
    yaw_max: float = .6           # rad/s
    confidence_ref: float = .35   # detector confidence that counts as full confidence
    age_decay: float = .5         # 1/s, confidence decay with the age of the last measurement
    step_v: float = .15           # AC: perturbation of one command component
    step_yaw: float = .15
    horizon_s: float = 1.
    lag_s: float = .45            # AC: first-order lag of the PX4 velocity loop


@dataclass
class Estimate:
    """What the guidance may see. Positions and velocities in the yaw frame."""
    r: np.ndarray                 # target relative position
    vt: np.ndarray                # target velocity
    v: np.ndarray                 # own velocity
    height: float                 # own height above the water
    confidence: float
    age: float                    # s since the last accepted measurement


def saturate(c, g):
    c = np.array(c, dtype=float)
    n = float(np.hypot(c[0], c[1]))
    if n > g.vmax:
        c[:2] *= g.vmax/n
    c[2] = np.clip(c[2], -g.vzmax, g.vzmax)
    c[3] = np.clip(c[3], -g.yaw_max, g.yaw_max)
    return c


class Coordinates:
    """Proportional law on the estimated coordinates with target-velocity feed-forward."""
    name = 'coordinates'

    def __init__(self, config=GuidanceConfig()):
        self.g = config

    def reset(self):
        pass

    def law(self, e):
        g = self.g
        bearing = np.arctan2(e.r[1], e.r[0])
        distance = float(np.hypot(e.r[0], e.r[1]))
        u = e.r[:2]/max(distance, 1e-3)
        v = e.vt[:2]+g.kp*(distance-g.standoff_m)*u
        return np.array([v[0], v[1], g.kz*(g.height_m-e.height), g.kyaw*bearing])

    def __call__(self, e):
        return saturate(self.law(e), self.g)


class DirectionalConfidence(Coordinates):
    """Same direction, magnitude scaled by the confidence of the observation; zero confidence stops the pursuit."""
    name = 'dce'

    def weight(self, e):
        return float(min(1., e.confidence/self.g.confidence_ref)*np.exp(-self.g.age_decay*e.age))

    def __call__(self, e):
        c = self.law(e)
        c[[0, 1, 3]] *= self.weight(e)
        return saturate(c, self.g)


class ActionContrast(Coordinates):
    """Eight perturbations of the previous command and the command itself, each predicted over one second; the
    cheapest one is sent. The cost is that of the tracking task, the prediction a first-order velocity response."""
    name = 'action_contrast'

    def __init__(self, config=GuidanceConfig()):
        super().__init__(config)
        self.reset()

    def reset(self):
        self.previous = np.zeros(4)

    def candidates(self):
        d = np.diag([self.g.step_v, self.g.step_v, self.g.step_v, self.g.step_yaw])
        return np.array([saturate(c, self.g) for c in np.vstack([self.previous, self.previous+d, self.previous-d])])

    def costs(self, e, c):
        g, h = self.g, self.g.horizon_s
        gain = h-g.lag_s*(1-np.exp(-h/g.lag_s))          # displacement of a first-order response to a step
        own = e.v[:3]*h+(c[:, :3]-e.v[:3])*gain
        r = e.r[:2]+e.vt[:2]*h-own[:, :2]
        distance = np.hypot(r[:, 0], r[:, 1])
        bearing = np.arctan2(r[:, 1], r[:, 0])-c[:, 3]*h
        bearing = (bearing+np.pi) % (2*np.pi)-np.pi
        height = e.height+own[:, 2]
        # End velocity relative to the target keeps the minimum of the cost at a steady pursuit.
        vend = e.v[:2]+(c[:, :2]-e.v[:2])*(1-np.exp(-h/g.lag_s))
        return ((distance-g.standoff_m)**2+.5*np.sum((vend-e.vt[:2])**2, axis=1)+(height-g.height_m)**2
                +bearing**2+.02*np.sum((c-self.previous)**2, axis=1))

    def __call__(self, e):
        c = self.candidates()
        self.previous = c[int(np.argmin(self.costs(e, c)))]
        return self.previous.copy()


LAWS = {law.name: law for law in (Coordinates, DirectionalConfidence, ActionContrast)}
