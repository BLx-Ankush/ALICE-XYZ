"""From ALICE root run python -B -m rl_training.envs.verify."""
from hashlib import sha256
from itertools import product
import json
import os
from pathlib import Path
import platform
import time
import unittest

from alice_paths import build_env

os.environ.update(build_env())
os.environ['MPLCONFIGDIR'] = str(Path(os.environ['TMP'])/'mpl')
os.environ['OMP_NUM_THREADS'] = os.environ['OPENBLAS_NUM_THREADS'] = '1'

import gymnasium
import mujoco as mj
import numpy as np
import stable_baselines3 as sb3
from stable_baselines3.common.env_checker import check_env

from . import AliceLocomotionBalanceEnv as Loco, AliceWholeBodyArmGraspEnv as Arm
from . import AliceStewartGazeStabilizerEnv as Gaze
from .plant import ROOT, SOURCE, WHEELS, JAWS, PIT_EDGE
from .optical import (MU, FRAME_US, PHASE_US, TICK_US, PIPELINE, LOOKAHEAD,
                      SPEED, SHORT_RANGE_SPEED, safe_speed)
from .tasks import stewart_command
from .baselines import balance, level, lift

HERE = Path(__file__).parent
REPORT = {'python': platform.python_version(), 'mujoco': mj.__version__,
          'gymnasium': gymnasium.__version__, 'stable_baselines3': sb3.__version__,
          'model_sha256': sha256(SOURCE.read_bytes()).hexdigest(),
          'physics_hz': 500, 'limitations': [
              'Simulated virtual plant. Sensor acquisition latency, electrical transients and physical motor constants require measurement.',
              'Pit test uses persistent 4/16 zone drops, simulated optics, IMU and active CoM balance recovery. Jaw pads and load are contact proxies.',
              'No trained policy or hardware qualification. The neutral Stewart pose is sensitive to load.']}


def hashes():
    checks = {}
    for gate, name, count in [('gate1', 'cad/exports/gate1_final/release_sha256.json', 361),
                              ('gate2', 'pcb/exports/gate2_sha256.json', 257)]:
        manifest = (ROOT/name).read_bytes()
        entries = json.loads(manifest)
        failed = [k for k, h in entries.items() if sha256((ROOT/k).read_bytes()).hexdigest() != h]
        if failed or len(entries) != count:
            raise ValueError((gate, failed, len(entries)))
        checks[gate] = {'verified': len(entries), 'manifest_sha256': sha256(manifest).hexdigest()}
    return checks


class Gate3(unittest.TestCase):
    def test_checker(self):
        result = REPORT['sb3'] = {}
        for cls in (Loco, Arm, Gaze):
            env = cls()
            env.action_space.seed(103)
            check_env(env, warn=True)
            obs, _ = env.reset(seed=203)
            twin = cls()
            obs2, _ = twin.reset(seed=203)
            np.testing.assert_array_equal(obs, obs2)
            durations = set()
            resets = 0
            finite = 0
            for _ in range(100):
                old = env.ticks
                obs, reward, fail, truncated, info = env.step(env.action_space.sample())
                durations.add(env.ticks-old)
                self.assertTrue(np.isfinite(reward) and np.isfinite(obs).all())
                self.assertFalse(env.data.warning.number.any())
                finite += 1
                if fail or truncated:
                    env.reset(seed=204+resets)
                    resets += 1
            self.assertEqual(durations, {2, 3} if cls == Loco else {10})
            result[cls.__name__] = dict(check_env=True, random_actions=finite, resets=resets,
                actuators=env.model.nu, robot_mass_kg=float(env.model.body_subtreemass[env.pelvis]),
                policy_Hz=env.hz, tick_pattern=sorted(durations), observation=len(obs),
                actions=env.action_space.shape[0], nonfinite=0)

    def test_drive(self):
        e = Loco(randomize=False)
        e.reset()
        plant = e.drive
        sequence = np.array([plant.delayed(np.ones(23)) for _ in range(12)])
        np.testing.assert_array_equal(sequence[:, 2], [0., 0., .5]+[1.]*9)
        np.testing.assert_array_equal(sequence[:, 0], [0.]*10+[1.]*2)
        e.reset()
        plant.queue.fill(1.)
        plant.apply(e.data, np.ones(23), False)
        full = e.data.ctrl.copy()
        self.assertLessEqual(np.max(np.abs(full[JAWS])), 10.)
        self.assertTrue((plant.amps <= plant.rail_limits+1.e-8).all())
        self.assertAlmostEqual(plant.amps[1], plant.rail_limits[1])
        e.data.qvel[plant.v[0]] = 7.
        e.data.qvel[plant.v[WHEELS]] = 15.
        plant.apply(e.data, np.ones(23), False)
        self.assertLess(e.data.ctrl[0], full[0])
        self.assertLess(e.data.ctrl[2], full[2])
        plant.apply(e.data, np.ones(23), True)
        self.assertTrue((e.data.ctrl[WHEELS] < 0.).all())
        self.assertGreater(plant.regen_W, 0.)
        watts = float(plant.regen_W)
        e.reset(options={'battery':14.6})
        e.data.qvel[plant.v[WHEELS]] = 15.
        plant.apply(e.data, np.ones(23), True)
        self.assertEqual(plant.regen_W, 0.)
        e.reset()
        plant.queue.fill(.001)
        plant.apply(e.data, np.full(23, .001), False)
        self.assertEqual(e.data.ctrl[0], 0.)
        REPORT['actuation'] = dict(wheel_fifo_ms=5, servo_fifo_ms=20, rail_limits_A=plant.rail_limits.tolist(),
            hip_stall_Nm=float(full[0]), sample_regen_W=watts, battery_full_regen_W=0., jaw_cap_N=10.)

    def test_acquisition(self):
        env = Loco(randomize=False)
        env.reset(options={'speed': 3.})
        c = env.cliff
        self.assertEqual(c.rays.shape, (4, 16, 3))
        self.assertFalse(c.completed.any())
        for tick in range(1, 60):
            env.tick()
            for i, t in enumerate(c.completed):
                phase = PHASE_US*(i % 2)
                frames = (tick*TICK_US-phase)//FRAME_US
                self.assertEqual(t, phase+frames*FRAME_US if frames > 0 else 0)
            self.assertLessEqual(abs(env.speed), SPEED)
        self.assertEqual(env.speed, SPEED)
        self.assertTrue(c.inertial([0., 0., 9.81], .40, 7.))
        c.reset()
        for _ in range(4):
            falling = c.inertial([0., 0., 0.], 0., 0.)
        self.assertTrue(falling)
        self.assertTrue(np.isclose(safe_speed(0.)**2/(2*MU*9.81)+PIPELINE*safe_speed(0.), LOOKAHEAD))
        self.assertEqual(safe_speed(2.), 0.)
        env.reset(options={'vx': .8})
        env.tick()
        self.assertTrue(env.brake)
        REPORT['acquisition'] = dict(frame_us=FRAME_US, phase_us=PHASE_US,
            imu_us=TICK_US, zones=16, quorum=4, nominal_lookahead_mm=LOOKAHEAD*1000,
            budget_ms=PIPELINE*1000, friction=MU, command_cap_m_s=SPEED, fallback_cap_m_s=SHORT_RANGE_SPEED,
            steady_bound_m_s=safe_speed(0.), overspeed_veto=True, pitch_and_drop_veto=True)

    def test_ledge(self):
        trials = REPORT['pit'] = {}
        for limited, (label, sign) in product((False, True), [('front', 1.), ('rear', -1.)]):
            cap = SHORT_RANGE_SPEED if limited else SPEED
            if limited:
                label += '_80mm'
            env = Loco(terrain='pit', randomize=False, duration=10.)
            env.model.geom_friction[:, 0] = MU
            env.reset(options={'speed': 2*SPEED*sign, 'limited_view': limited,
                               'x': .90*sign if limited else 0.})
            first = None
            positions, speeds = [], []
            for i in range(5000):
                if i % 5 in (0, 2):
                    env.set_target(balance(env.observe(), (2*i+1)//5))
                if first is None and env.cliff.raw.max() > .035:
                    first = i
                    sighting = env.axle[0]*sign
                    approach = env.vx*sign
                    self.assertGreater(approach, .85*cap)
                    self.assertEqual(env.speed, sign*cap)
                    self.assertLessEqual(approach, safe_speed(approach))
                    if limited:
                        self.assertTrue(LOOKAHEAD-.001 <= PIT_EDGE-sighting <= LOOKAHEAD)
                    else:
                        self.assertGreater(PIT_EDGE-sighting, LOOKAHEAD)
                previous = env.data.xpos[env.wheels, 0].copy()
                env.tick()
                wheels = env.data.xpos[env.wheels, 0]
                positions.append(wheels*sign)
                speeds.append([env.vx, *((wheels-previous)/.002),
                               *(env.data.qvel[env.drive.v[WHEELS]]*.055)])
                self.assertLess(abs(env.base[:2]).max(), .6)
                self.assertGreater(env.data.qpos[2], .1)
                if i == env.brake_tick:
                    self.assertIsNotNone(first)
                    torque = env.data.ctrl[WHEELS].copy()
                    self.assertTrue((torque*sign < 0.).all())
                    delay = (i-first)*TICK_US
                    self.assertGreaterEqual(delay, FRAME_US)
                    self.assertLessEqual(delay+TICK_US, PIPELINE*1e6)
                    depth = float(env.drop.max()*1000)
                    self.assertTrue(165 < depth < 185)
                if env.brake and i-env.brake_tick == 1900:
                    break
            self.assertTrue(env.brake)
            margin = PIT_EDGE-np.max(positions)
            self.assertGreater(margin, 0.)
            residual = np.abs(speeds[-250:]).max()
            drift = np.ptp(positions[-250:], axis=0).max()
            self.assertLess(residual, .0001)
            self.assertLess(drift, .00005)
            trials[label] = dict(drop_mm=depth, raw_tick=first, brake_tick=env.brake_tick,
                command_cap_m_s=cap, masked_until_80mm=limited,
                approach_m_s=approach, time_to_braking_torque_upper_bound_ms=(delay+TICK_US)/1000,
                wheel_torque_Nm=torque.tolist(), sighting_margin_mm=1000*(PIT_EDGE-sighting),
                peak_forward_excursion_mm=1000*(np.max(positions)-sighting),
                axle_margin_mm=1000*margin, final_speed_m_s=env.vx,
                peak_recovery_body_speed_m_s=float(np.max(np.abs(np.asarray(speeds)[env.brake_tick:,0]))),
                settled_window_ms=500, settled_max_abs_speed_m_s=residual, settled_drift_mm=1000*drift)

    def test_traversal(self):
        result = REPORT['balance'] = {}
        for track in ('flat', 'slope', 'curb', 'stair'):
            env = Loco(track, randomize=False)
            obs, _ = env.reset(seed=8, options={'speed': .34})
            start = time.perf_counter()
            peak = -.1
            roll = []
            for i in range(800):
                obs, reward, done, trunc, _ = env.step(balance(obs, i))
                self.assertFalse(done or trunc or env.brake)
                peak = max(peak, env.data.xpos[env.wheels, 2].max())
                roll.append(abs(float(obs[1])))
            self.assertEqual(env.ticks, 2000)
            self.assertGreater(env.axle[0], .55)
            if track == 'slope':
                self.assertLess(np.mean(roll[-100:]), .05)
            if track == 'curb':
                self.assertGreater(peak, .070)
            if track == 'stair':
                self.assertGreater(peak, .080)
            result[track] = dict(distance_m=float(env.axle[0]), peak_axle_z_m=float(peak),
                simulated_s=env.data.time, elapsed_s=time.perf_counter()-start,
                final_speed_m_s=env.vx, target_m_s=.34, final_mean_abs_roll_rad=float(np.mean(roll[-100:])))

    def test_payload(self):
        env = Arm(randomize=False)
        env.reset(seed=9)
        for i in range(50):
            obs, _, done, _, info = env.step(lift(env, i))
            self.assertFalse(done)
            self.assertLessEqual(np.max(np.abs(env.data.ctrl[JAWS])), 10.)
        self.assertGreater(info['payload_lift_m'], .025)
        self.assertEqual(info['pad_contacts'], 4)
        self.assertLess(abs(info['com_error_m']), .01)
        self.assertGreater(abs(info['counterlean_rad']), .04)
        REPORT['payload'] = {k:info[k] for k in ('payload_lift_m', 'pad_contacts', 'com_error_m', 'counterlean_rad')}
        REPORT['payload']['mass_kg'] = float(env.model.body_mass[env.bar])

    def test_stewart(self):
        for corner in product([-1., 1.], repeat=6):
            self.assertTrue(np.isfinite(stewart_command(corner*Gaze.scale)).all())
        trials = REPORT['stewart'] = {}
        for label in ('neutral_diagnostic', 'level'):
            env = Gaze(randomize=False)
            obs, _ = env.reset(seed=27)
            err, pitch, residual = [], [], []
            for _ in range(50):
                act = level(obs) if label == 'level' else np.zeros(6)
                obs, _, done, _, info = env.step(act)
                self.assertFalse(done)
                pitch.append(float(obs[1]))
                err.append(float(np.linalg.norm(obs[3:6]-obs[9:12])))
                for i in range(1, 7):
                    idx = env.model.equality('ball_head_'+str(i)).id
                    self.assertTrue(env.data.eq_active[idx])
                    sel = (env.data.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY) & (env.data.efc_id==idx)
                    self.assertEqual(sel.sum(), 3)
                    residual.append(float(np.linalg.norm(env.data.efc_pos[sel])))
            trials[label] = dict(peak_constraint_residual_mm=max(residual)*1000,
                final_pitch_rad=float(obs[4]), mean_tracking_error_rad=float(np.mean(err[-20:])),
                pelvis_pitch_swing_rad=float(np.ptp(pitch)), active_loops=6)
        self.assertLess(trials['level']['mean_tracking_error_rad'], .06)
        self.assertLess(trials['level']['peak_constraint_residual_mm'], .5)


if __name__ == '__main__':
    REPORT['integrity_start'] = hashes()
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Gate3))
    REPORT['integrity_end'] = hashes()
    REPORT['source_hashes'] = {p.name: sha256(p.read_bytes()).hexdigest() for p in sorted(HERE.glob('*.py'))}
    REPORT.update(tests=result.testsRun, passed=result.wasSuccessful() and REPORT['integrity_end']==REPORT['integrity_start'],
                  failures=[str(case) for case, msg in result.errors+result.failures])
    (HERE/'verification.json').write_text(json.dumps(REPORT, indent=2, allow_nan=False)+'\n', encoding='utf8')
    raise SystemExit(int(not REPORT['passed']))
