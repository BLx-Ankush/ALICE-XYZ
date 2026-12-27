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
from .plant import ROOT, SOURCE, WHEELS, JAWS
from .tasks import stewart_command
from .baselines import balance, level, lift

HERE = Path(__file__).parent
REPORT = {'python': platform.python_version(), 'mujoco': mj.__version__,
          'gymnasium': gymnasium.__version__, 'stable_baselines3': sb3.__version__,
          'model_sha256': sha256(SOURCE.read_bytes()).hexdigest(),
          'physics_hz': 500, 'limitations': [
              'Simulated virtual plant. Sensor acquisition latency, electrical transients and physical motor constants require measurement.',
              'The pit timing assumes ideal 500 Hz ranges. The jaw pads and two-handle load are contact proxies.',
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

    def test_ledge(self):
        trials = REPORT['pit'] = {}
        for label, sign, x in [('front', 1., .122), ('rear', -1., -.113)]:
            env = Loco(terrain='pit', randomize=False)
            env.reset(options={'x': x, 'vx': .35*sign})
            self.assertLess(env.drop.max(), .001)
            env.command[WHEELS] = sign
            env.tick()
            depth = float(env.drop.max()*1000)
            self.assertTrue(179 < depth < 181)
            env.tick()
            self.assertTrue(env.brake)
            self.assertTrue((env.data.ctrl[WHEELS]*sign < 0).all())
            self.assertLess(env.ticks*2, 10)
            self.assertGreater(.22-abs(env.axle[0]), .055)
            self.assertEqual(env.brake_tick, 1)
            trials[label] = dict(drop_mm=depth, time_to_first_ray_upper_bound_ms=2,
                time_to_braking_torque_upper_bound_ms=env.ticks*2,
                wheel_torque_Nm=env.data.ctrl[WHEELS].tolist(),
                axle_margin_mm=1000*(.22-abs(env.axle[0])))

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
