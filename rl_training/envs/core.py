"""Shared sensor and safety loop. No renderer, no OpenGL context, no network."""
from math import atan2, hypot
import gymnasium as gym
import mujoco as mj
import numpy as np

from .plant import Actuators, WHEELS, arena
from .optical import CliffObserver


def rpy(mat):
    a, b, c, d, e, f, g, h, i = mat
    return np.array((atan2(h, i), atan2(-g, hypot(h, i)), atan2(d, a)))


class AliceBase(gym.Env):
    metadata = {"render_modes": []}
    payload = False
    overspeed = False
    hz = 50

    def __init__(self, actions, terrain, *, randomize=True, duration=6.):
        super().__init__()
        self.terrain = terrain
        self.randomize = randomize
        self.max_ticks = round(duration*500)
        if self.max_ticks < 10:
            raise ValueError('duration must span at least 20 ms')
        self.model, self.offsets = arena(terrain, self.payload)
        self.data = mj.MjData(self.model)
        self.drive = Actuators(self.model)
        self.pelvis = self.model.body('pelvis').id
        self.wheels = [self.model.body('wheel_'+s+'_body').id for s in 'LR']
        self.head = self.model.body('head_plate').id
        self.action_space = gym.spaces.Box(-1., 1., shape=(actions,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-1e5, 1e5, shape=(12,), dtype=np.float32)
        self.cliff = CliffObserver()
        self.command = np.zeros(23)

    def sample(self):
        d = self.data
        self.base = rpy(d.xmat[self.pelvis])
        self.imu = self.base + self.np_random.normal(0, self.noise*.001, 3)
        self.gyro = d.qvel[3:6] + self.np_random.normal(0, self.noise*.005, 3)
        self.drop = self.cliff.sample(self)
        self.vx = float(d.qvel[:3] @ d.xmat[self.pelvis].reshape(3, 3)[:, 0])
        self.axle = d.xpos[self.wheels].mean(axis=0)
        self.com = d.subtree_com[self.pelvis].copy()
        self.arm_offset = 0.
        if self.payload:
            self.arm_offset = self.com[0] - d.xpos[self.pelvis, 0]
            if self.contacts:
                self.com = (self.com*4.45182 + .25*d.xipos[self.bar])/4.70182
                self.arm_offset = self.com[0] - d.xpos[self.pelvis, 0]
        self.com_error = float(self.com[0] - self.axle[0])

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        m, d = self.model, self.data
        mj.mj_resetData(m, d)
        self.ticks = self.phase = self.steps = 0
        self.brake = False
        self.brake_tick = None
        self.noise = 1. if self.randomize else 0.
        volts = self.np_random.uniform(10.2, 14.6) if self.randomize else 12.8
        scale = self.np_random.uniform(.90, 1., 23) if self.randomize else np.ones(23)
        bus = float(options.get('battery', volts))
        if not 10.2 <= bus <= 14.6:
            raise ValueError('battery must be 10.2..14.6 V loaded')
        d.qpos[0] = options.get('x', 0.)
        d.qvel[0] = options.get('vx', 0.)
        d.qvel[self.drive.v[WHEELS]] = d.qvel[0]/.055
        if self.terrain == 'slope':
            d.qpos[3:7] = [np.cos(.025), np.sin(.025), 0., 0.]
        self.command.fill(0.)
        self.contacts = 0
        self.reset_task(options)
        mj.mj_forward(m, d)
        self.drive.reset(self.command, bus, scale)
        self.cliff.reset()
        self.sample()
        return self.observe(), self.info()

    def balance(self):
        # For stationary upper-body tasks, move the contact patch under the CoM.
        self.command[[2, 5]] = np.clip(21*self.com_error + .56*self.gyro[1]
                                       + 1.6*self.vx, -.83, .83)

    def tick(self):
        d = self.data
        self.update_servo()
        if (self.drop.max() > .035 or abs(self.imu[:2]).max() > .60
                or self.cliff.imu_trip or self.overspeed):
            if not self.brake:
                self.brake_tick = self.ticks
            self.brake = True
        hard_brake = self.brake
        if self.brake:
            # Local brake has priority over both delayed and incoming actions.
            self.command[WHEELS] = 0.
            if self.ticks == self.brake_tick:
                self.hold_pose = self.drive.queue[(self.drive.cursor-1) % 11, :6].copy()
                self.hold_pose[WHEELS] = 0.
            self.command[:6] = self.hold_pose
            if self.ticks > self.brake_tick and abs(self.imu[:2]).max() < .60:
                # A locked axle tips an inverted pendulum. After the immediate
                # veto, only the local zero-speed balance controller has authority.
                hard_brake = False
                self.command[WHEELS] = np.clip(27*self.com_error+.56*self.gyro[1]+3.2*self.vx, -1., 1.)
        self.applied = self.drive.apply(d, self.command, hard_brake)
        mj.mj_step(self.model, d)
        self.ticks += 1
        # mj_step leaves transforms at the start of the interval. Refresh before ray tests.
        mj.mj_kinematics(self.model, d)
        mj.mj_comPos(self.model, d)
        mj.mj_comVel(self.model, d)
        if self.payload:
            self.measure_contacts()
        self.sample()
        if d.warning.number.any() or not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError((self.ticks, d.warning.number))

    def info(self):
        return dict(ticks=self.ticks, sim_s=self.ticks*.002, brake=self.brake,
                    brake_tick=self.brake_tick, drop_mm=self.drop*1000,
                    tof_frame_us=self.cliff.completed.copy(), imu_trip=bool(self.cliff.imu_trip),
                    amps=self.drive.amps.copy(), regen_W=float(self.drive.regen_W),
                    com_error_m=self.com_error, loaded_voltage_V=self.drive.bus)

    def step(self, action):
        act = np.asarray(action, dtype=float)
        if act.shape != self.action_space.shape or not np.isfinite(act).all():
            raise ValueError('Expected a finite action of shape '+str(self.action_space.shape))
        self.set_target(np.clip(act, -1., 1.))
        self.steps += 1
        self.phase += 500
        intervals, self.phase = divmod(self.phase, self.hz)
        for _ in range(intervals):
            self.tick()
        obs = self.observe()
        reward = float(self.score() - .0005*(act@act))
        if not np.isfinite(obs).all() or not np.isfinite(reward):
            raise FloatingPointError('nonfinite observation or reward')
        failed = bool(abs(self.base[:2]).max() > .7 or self.data.qpos[2] < .1)
        return obs, reward - 3.*failed, failed, self.ticks >= self.max_ticks, self.info()
