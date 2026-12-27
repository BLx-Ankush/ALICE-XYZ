"""4×4 virtual ToF acquisition, inertial veto and speed envelope. SI units."""
from collections import deque
from math import sqrt
import json

import mujoco as mj
import numpy as np

from .plant import ROOT, RAY_MASK, TOFS, PIT_EDGE

FRAME_US, PHASE_US, TICK_US = 16700, 8350, 2000
LOOKAHEAD, PIPELINE, MU, SPEED = .080, .045, .30, .35
SHORT_RANGE_SPEED = .15


def safe_speed(v):
    a = MU*9.81
    bound = sqrt(2*a*max(0., LOOKAHEAD-abs(v)*PIPELINE))
    steady = sqrt((a*PIPELINE)**2+2*a*LOOKAHEAD)-a*PIPELINE
    return min(bound, steady)


class CliffObserver:
    def __init__(self):
        audit = ROOT/'cad/exports/gate1_final/gate1_zero_gap_freeze_audit.json'
        poses = json.loads(audit.read_bytes())['cliff']['poses']['standing_neutral']
        self.offsets = np.array([poses[key]['origin'] for key in TOFS])*.001
        self.nominal = self.offsets[:, 2].copy()
        self.offsets[:, 2] -= .195
        # A square 45° simulated aperture, sampled at sixteen zone centres.
        axes = np.array([poses[key]['axis'] for key in TOFS])
        side = np.cross([0, 0, 1], axes)
        side /= np.linalg.norm(side, axis=1, keepdims=True)
        u, v = np.meshgrid(*[np.tan(np.deg2rad(np.arange(-1.5, 2)*11.25))]*2)
        rays = (axes[:, None] + u.reshape(1, 16, 1)*side[:, None]
                + v.reshape(1, 16, 1)*np.cross(axes, side)[:, None])
        self.rays = rays/np.linalg.norm(rays, axis=2, keepdims=True)
        self.ids = np.empty(16, np.int32)
        self.dist = np.empty((4, 16))

    def reset(self):
        self.history = deque(maxlen=11)
        self.completed = np.zeros(4, dtype=int)
        self.drop = np.zeros(4)
        self.proper_g = 1.

    def inertial(self, accel, pitch, rate):
        # Simulated accelerometer bandwidth suppresses single-step contact impulses.
        self.proper_g += .2*(np.linalg.norm(accel)/9.81-self.proper_g)
        return self.proper_g < .45 or abs(pitch+.02*rate) > .52

    def sample(self, env):
        d, body = env.data, env.pelvis
        rotation = d.xmat[body].reshape(3, 3)
        positions = d.xpos[body] + self.offsets@rotation.T
        rays = self.rays@rotation.T
        for i in range(4):
            mj.mj_multiRay(env.model, d, positions[i], rays[i].ravel(), RAY_MASK,
                           True, -1, self.ids, self.dist[i], None, 16, 4.)
        # Gravity projection removes pitch dependence from oblique ranges.
        zones = np.where(self.dist < 0., 1., -self.dist*rays[:, :, 2]-self.nominal[:, None])
        if getattr(env, 'limited_view', False):
            # Adversarial pit fixture. Suppress real returns as false floor
            # until the corresponding lip is within 80 mm of the wheel axis.
            x = d.xpos[env.wheels, 0].mean()
            if PIT_EDGE-x > LOOKAHEAD:
                zones[:2] = 0.
            if PIT_EDGE+x > LOOKAHEAD:
                zones[2:] = 0.
        zones += env.np_random.normal(0, env.noise*.0008, zones.shape)
        self.raw = np.partition(zones, -4, axis=1)[:, -4]
        now = env.ticks*TICK_US
        self.history.append((now, zones))
        for ch in range(4):
            start = self.completed[ch] or PHASE_US*(ch % 2)
            if now >= start+FRAME_US:
                # Require a full interval of persistent returns. Include the
                # preceding sample at a fractional boundary, never future data.
                frame = np.min([z[ch] for t, z in self.history
                                if start-TICK_US < t <= start+FRAME_US], axis=0)
                self.drop[ch] = np.partition(frame, -4)[-4]
                self.completed[ch] = start+FRAME_US
        self.imu_trip = self.inertial(d.qacc[:3]-env.model.opt.gravity, env.imu[1], env.gyro[1])
        return self.drop.copy()
