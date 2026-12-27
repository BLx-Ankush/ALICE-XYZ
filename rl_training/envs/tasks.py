"""Three ALICE policy heads operating on a single 23-drive plant."""
import math
import numpy as np
import mujoco as mj

from cad import stewart_ik as ik
from .core import AliceBase, rpy
from .plant import ARM_START, JAWS, WHEELS
from .optical import safe_speed, SPEED, SHORT_RANGE_SPEED


class AliceLocomotionBalanceEnv(AliceBase):
    hz = 200

    def __init__(self, terrain='flat', **kwargs):
        super().__init__(6, terrain, **kwargs)

    def reset_task(self, options):
        self.limited_view = bool(options.get('limited_view', False))
        if self.limited_view and self.terrain != 'pit':
            raise ValueError('limited_view is a pit fault fixture')
        self.request = options.get('speed', self.np_random.uniform(-.25, .5))
        self.yaw_rate = options.get('yaw_rate', 0.)
        self.start_x = self.data.qpos[0]

    def sample(self):
        super().sample()
        limit = safe_speed(self.vx)
        self.overspeed = abs(self.vx) > limit
        self.speed_limit = min(limit, SHORT_RANGE_SPEED if self.limited_view else SPEED)
        self.speed = (0. if self.brake or not self.cliff.completed.all()
                      else np.clip(self.request, -self.speed_limit, self.speed_limit))

    def set_target(self, action):
        self.command[:6] = action * [.30, .30, 1., .30, .30, 1.]

    def observe(self):
        return np.array([self.imu[1], self.imu[0], self.gyro[1], self.gyro[0],
                         self.vx, self.speed, self.gyro[2], self.yaw_rate,
                         *(self.drop/.18)], np.float32)

    def update_servo(self):
        # This policy commands both hip-knee pairs independently.
        pass

    def score(self):
        goal = 0. if self.brake else self.speed
        tracking = np.exp(-5*(goal - self.vx)**2 - (self.yaw_rate-self.gyro[2])**2)
        leveling = np.exp(-22*np.sum(self.base[:2]**2))
        rise = 0.
        if self.terrain in ('stair', 'curb'):
            rise = min(1., max(0., (self.axle[2]-.055)/.015))
        unsafe = self.brake and abs(self.vx) > .02
        return tracking + .7*leveling + .25*rise - 1.5*unsafe - 4*abs(self.com_error)


class AliceWholeBodyArmGraspEnv(AliceBase):
    payload = True

    def __init__(self, terrain='flat', **kwargs):
        super().__init__(8, terrain, **kwargs)
        self.bar = self.model.body('payload').id
        self.pads = [self.model.geom('finger_'+s+'_'+n+'_pad').id
                     for s in 'LR' for n in '12']
        self.handles = [self.model.geom('handle_'+s).id for s in 'LR']
        self.low, self.high = self.drive.ranges[7:15].T
        self.closure = np.zeros(2)

    def reset_task(self, options):
        m, d = self.model, self.data
        d.qpos[self.drive.q[7:15]] = ARM_START
        self.command[7:15] = ARM_START
        for side in 'LR':
            d.joint('gripper_'+side+'__opposed').qpos[0] = ARM_START[3]
        mj.mj_forward(m, d)
        center = d.geom_xpos[self.pads].mean(axis=0)
        self.initial_height = center[2]
        d.joint('load_free').qpos[:3] = center
        self.lift_goal = options.get('lift_m', .025)
        self.closure.fill(0.)
        self.lean = 0.
        self.contacts = 0
        self.target = ARM_START.copy()

    def measure_contacts(self):
        touching = set()
        for c in self.data.contact:
            a, b = c.geom
            if a in self.handles and b in self.pads:
                touching.add(b)
            if b in self.handles and a in self.pads:
                touching.add(a)
        self.contacts = len(touching)
        self.closure = np.abs(self.data.ctrl[JAWS]) / 10.

    def observe(self):
        return np.array([self.imu[1], self.imu[0], *self.data.qpos[self.drive.q[7:15]],
                         *self.closure], np.float32)

    def set_target(self, action):
        self.target = self.low + (action+1)*.5*(self.high-self.low)

    def update_servo(self):
        # Calibrated counter-lean demand is low-pass filtered for load transfer.
        desired = np.clip(-self.arm_offset/.14, -.45, .45)
        self.lean += .035*(desired-self.lean)
        self.command[[0, 3]] = self.lean
        self.balance()
        # Limit arm slew. Jaw force and current limits apply downstream of the FIFO.
        rate = np.tile([.005, .004, .005, .00018], 2)
        self.command[7:15] += np.clip(self.target-self.command[7:15], -rate, rate)

    def info(self):
        return dict(super().info(), pad_contacts=self.contacts,
                    payload_lift_m=float(self.data.xpos[self.bar, 2]-self.initial_height),
                    counterlean_rad=self.lean)

    def score(self):
        d = self.data
        pad_centers = d.geom_xpos[self.pads].reshape(2, 2, 3).mean(axis=1)
        gap = np.linalg.norm(pad_centers-d.geom_xpos[self.handles], axis=1).sum()
        lift = d.xpos[self.bar, 2] - self.initial_height
        held = self.contacts == 4
        return (np.exp(-20*gap) + self.contacts*.25 +
                2.*held*np.exp(-800*(lift-self.lift_goal)**2) -
                12*abs(self.com_error) - 2*np.linalg.norm(self.base[:2]))


def stewart_command(pose):
    """mm, rad -> neutral-relative rad without rounding the solver output."""
    sol = ik.solve_stewart_ik(*pose[:3], *np.rad2deg(pose[3:]))
    lever = sol['B'] - ik.HORN_ORIGINS
    return np.arctan2(lever[:, 2], (lever*ik.W_ZERO).sum(axis=1)) + np.deg2rad(4.)


def smooth7(t):
    return t**4*(35 + t*(-84 + t*(70-20*t)))


class AliceStewartGazeStabilizerEnv(AliceBase):
    scale = np.array([3., 3., 4., .08, .08, .12])

    def __init__(self, terrain='bump', **kwargs):
        super().__init__(6, terrain, **kwargs)
        # Derivative weights of a seventh-order transition. End jerk is zero.
        self.kernel = np.diff(smooth7(np.linspace(0., 1., 51)))
        self.history = np.zeros((50, 6))

    def reset_task(self, options):
        self.history.fill(0.)
        self.command[[0, 3]] = .18
        self.data.qpos[self.drive.q[[0, 3]]] = .18
        self.data.qpos[2] -= .14*(1.-math.cos(.18))
        self.command[15:21] = 0.
        self.gaze = np.asarray(options.get('gaze', [0., 0., .06]))
        self.expression = options.get('expression', .018)
        self.next_pose = np.zeros(6)
        self.angular_rate = np.zeros(3)
        self.head_angles = np.zeros(3)
        self.prev_rate = np.zeros(3)
        self.head_rate_change = 0.
        self.amplitude = options.get('disturbance_Nm', .24)
        self.gesture = np.zeros(3)

    def observe(self):
        return np.array([*self.imu, *self.head_angles, *self.angular_rate,
                         *(self.gaze+self.gesture)], np.float32)

    def set_target(self, action):
        self.next_pose = stewart_command(action*self.scale)

    def update_servo(self):
        self.balance()
        t = self.data.time
        self.gesture[:] = self.expression * np.array([math.sin(5*t), math.sin(8*t), 0])
        self.history[1:] = self.history[:-1]
        self.history[0] = self.next_pose
        self.command[15:21] = self.kernel @ self.history
        # Pitch the actual free pelvis through an external moment, never teleport it.
        self.data.xfrc_applied[self.pelvis, 4] = self.amplitude*math.sin(12*t)

    def sample(self):
        super().sample()
        self.head_angles = rpy(self.data.xmat[self.head]) + self.np_random.normal(0, self.noise*.001, 3)
        self.prev_rate = self.angular_rate.copy()
        velocity = np.empty(6)
        mj.mj_objectVelocity(self.model, self.data, mj.mjtObj.mjOBJ_BODY,
                             self.head, velocity, 1)
        self.angular_rate = velocity[:3] + self.np_random.normal(0, self.noise*.005, 3)
        self.head_rate_change = float(np.linalg.norm(self.angular_rate-self.prev_rate))

    def score(self):
        error = self.head_angles - self.gaze - self.gesture
        return (np.exp(-150*(error@error)) - .025*self.head_rate_change
                - .01*np.linalg.norm(self.angular_rate) - abs(self.com_error))
