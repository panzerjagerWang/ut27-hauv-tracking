"""Target and height estimation from one camera pair, the PX4 state and the depth gauge.

The target filter works in a heading-fixed relative frame (world axes by the PX4 yaw, origin at the vehicle). It needs
the own velocity, not the own position, so a GNSS position jump cannot move the target.
"""
from collections import deque
import numpy as np

FX, HALF_W, HALF_H, BASELINE = 300.83155742003754, 384., 246., .025
DEPRESSION = np.deg2rad(50.)
CAMERA = np.array([.2, 0., -.03])          # camera position in the body frame (forward, left, up)
OPTICAL = np.column_stack([[0., -1., 0.], [-np.sin(DEPRESSION), 0., -np.cos(DEPRESSION)],
                           [np.cos(DEPRESSION), 0., -np.sin(DEPRESSION)]])
TARGET_DEPTH = .08                         # hull centre of the floating submarine below the surface
RANGING = ('stereo', 'mono', 'fused', 'plane')
HEIGHT = ('px4', 'imu', 'vision', 'radar')


def stereo_sigma(z, sigma_px=1.639):
    return sigma_px*z*z/(FX*BASELINE)


def mono_sigma(z, rel=.171):
    return rel*z


def euler_matrix(roll, pitch, yaw):
    """Body (forward, left, up) to heading-fixed ENU."""
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return (np.array([[cy, -sy, 0.], [sy, cy, 0.], [0., 0., 1.]])@np.array([[cp, 0., sp], [0., 1., 0.], [-sp, 0., cp]])
            @np.array([[1., 0., 0.], [0., cr, -sr], [0., sr, cr]]))


MIN_DISPARITY = .5


def locate(ray, disparity, z_mono, r, ranging, height, in_water, z_prior=None):
    """Target relative to the vehicle and its covariance. ray: optical direction with unit depth, disparity in px,
    z_prior: depth of the tracked target along the optical axis, used for the stereo noise only."""
    optical = r@OPTICAL
    direction = optical@np.array([ray[0], ray[1], 1.])
    if ranging == 'plane' and not in_water and direction[2] < -.15:
        z = max(.3, (height+(r@CAMERA)[2]+TARGET_DEPTH)/-direction[2])
        sigma = max(.15, .2/-direction[2])          # .2 m height error over the slope of the ray
    elif ranging == 'stereo':
        if disparity < MIN_DISPARITY:
            return None, None
        z = FX*BASELINE/disparity
        sigma = stereo_sigma(z if z_prior is None else z_prior)
    elif ranging in ('mono', 'plane'):
        z, sigma = z_mono, mono_sigma(z_mono)
    else:
        # Inverse-variance fusion in the disparity domain, linearised at the size range: weights that use the noisy
        # stereo range itself favour short ranges and bias the result.
        s_stereo, s_mono = stereo_sigma(z_mono), mono_sigma(z_mono)
        z_stereo = z_mono-(disparity-FX*BASELINE/z_mono)*z_mono**2/(FX*BASELINE)
        a, b = s_stereo**-2, s_mono**-2
        z, sigma = (a*z_stereo+b*z_mono)/(a+b), (a+b)**-.5
    z = float(np.clip(z, .3, 15.))
    p = r@CAMERA+direction*z
    lateral = (.07*z)**2
    cov = optical@np.diag([lateral, lateral, 0.])@optical.T+sigma**2*np.outer(direction, direction)
    return p, cov+np.eye(3)*.02**2


class TargetFilter:
    def __init__(self, sigma_a=.25, gate=16., reseed=3, vmax=1.):
        self.sigma_a, self.gate, self.reseed, self.vmax = sigma_a, gate, reseed, vmax
        self.reset()

    def reset(self):
        self.x, self.P, self.ok, self.age, self.q, self.rejected, self.hits = np.zeros(5), np.eye(5), False, np.inf, 0., 0, 0
        self.motion = deque(maxlen=40)

    def predict(self, v_own, dt):
        v_own = np.asarray(v_own, float)
        self.motion.append(v_own*dt)
        if not self.ok:
            return
        f = np.eye(5); f[0, 3] = f[1, 4] = dt
        self.x = f@self.x
        self.x[:3] -= v_own*dt
        q = np.diag([.05**2, .05**2, .05**2, 0., 0.])*dt
        g = np.zeros((5, 2)); g[0, 0] = g[1, 1] = dt*dt/2; g[3, 0] = g[4, 1] = dt
        self.P = f@self.P@f.T+q+self.sigma_a**2*g@g.T
        self.age += dt

    def update(self, p, cov, q, lag_steps, dt):
        """p: position measured lag_steps ago relative to the vehicle at that time."""
        moved = sum(list(self.motion)[len(self.motion)-lag_steps:], np.zeros(3)) if lag_steps else np.zeros(3)
        lag = lag_steps*dt
        if not self.ok:
            self.x = np.r_[p-moved, 0., 0.]
            self.P = np.diag([0., 0., 0., .3, .3])**2; self.P[:3, :3] = cov
            self.ok, self.age, self.q, self.hits, self.rejected = True, lag, q, 1, 0
            return True
        h = np.zeros((3, 5)); h[:, :3] = np.eye(3); h[0, 3] = h[1, 4] = -lag
        innovation = p-moved-h@self.x
        s = h@self.P@h.T+cov
        if float(innovation@np.linalg.solve(s, innovation)) > self.gate:
            self.rejected += 1
            if self.rejected >= self.reseed:
                self.ok = False
                return self.update(p, cov, q, lag_steps, dt)
            return False
        k = self.P@h.T@np.linalg.inv(s)
        self.x = self.x+k@innovation
        self.P = (np.eye(5)-k@h)@self.P@(np.eye(5)-k@h).T+k@cov@k.T
        speed = float(np.hypot(*self.x[3:]))
        if speed > self.vmax:
            self.x[3:] *= self.vmax/speed
        self.age, self.q, self.rejected = lag, q, 0
        self.hits += 1
        return True


IMU_BIAS_SD = .045     # m/s^2. Lake flight of 2026-11-22: IMU height off by 0.7 m after 5 s and 2.2 m after 10 s.


class HeightFilter:
    """Height over the water from the launch height.
    px4     PX4 local height since lift-off (GNSS height reference, hull barometer off, as on the vehicle)
    imu     vertical specific force integrated from lift-off
    vision  the same integration, corrected by the geometry of the floating target; states height, speed, bias
    radar   an ideal downward rangefinder, the upper bound (none is fitted on the vehicle)
    The depth gauge takes over in the water for all of them.
    """

    def __init__(self, source, start):
        self.source, self.z0, self.start = source, None, start
        self.x, self.P = np.array([start, 0., 0.]), np.diag([.03**2, .02**2, IMU_BIAS_SD**2])

    @property
    def h(self):
        return float(self.x[0])

    @property
    def vz(self):
        return float(self.x[1])

    def depth(self, value):
        self.x[0] = -value

    def predict(self, z_px4, vz_px4, accel_up, dt, radar):
        if self.z0 is None:
            self.z0 = z_px4
        if self.source == 'px4':
            self.x[:2] = self.start+z_px4-self.z0, vz_px4
        elif self.source == 'radar':
            self.x[:2] = radar, vz_px4
        else:
            f = np.array([[1., dt, -.5*dt*dt], [0., 1., -dt], [0., 0., 1.]])
            self.x = f@self.x+np.array([.5*dt*dt, dt, 0.])*accel_up
            g = np.array([.5*dt*dt, dt, 0.])
            self.P = f@self.P@f.T+np.outer(g, g)*.3**2+np.diag([0., 0., .005**2*dt])

    def target(self, z_mono, ray, r, rise, gate=12.):
        """A floating target at size range z_mono: its vertical offset is the height at capture; rise is the climb since."""
        if self.source != 'vision':
            return
        down = -(r@CAMERA+(r@OPTICAL@np.array([ray[0], ray[1], 1.]))*z_mono)[2]-TARGET_DEPTH
        var = (.2*max(down, .5))**2
        innovation = down+rise-self.x[0]
        s = self.P[0, 0]+var
        if innovation**2 > gate*s:
            return
        k = self.P[:, 0]/s
        self.x = self.x+k*innovation
        self.P = self.P-np.outer(k, self.P[0])
