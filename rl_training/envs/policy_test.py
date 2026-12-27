"""Run the firmware headers via ctypes against the actual MuJoCo plant.
From the workspace root, Studio Python -B -m rl_training.envs.policy_test
"""
import ctypes as ct
import json
from hashlib import sha256
from pathlib import Path
import subprocess

import numpy as np
from alice_paths import build_env
from .tasks import (AliceLocomotionBalanceEnv as Loco, AliceWholeBodyArmGraspEnv as Arm,
                    AliceStewartGazeStabilizerEnv as Gaze, stewart_command)
from .plant import ROOT, SOURCE

HERE = Path(__file__).parent
CACHE = ROOT/'.cache/g3'
HEADERS = ROOT/'firmware/shared_protocol'


def compile_policies():
    CACHE.mkdir(parents=True, exist_ok=True)
    env = build_env()
    env.update(ZIG_GLOBAL_CACHE_DIR=str(CACHE/'zg'), ZIG_LOCAL_CACHE_DIR=str(CACHE/'zl'))
    lib = CACHE/'alice_policies.dll'
    args = [ROOT/'.cache/board1/vendor/ziglang/zig.exe', 'cc', '-x', 'c++', '-std=c++17',
            '-O2', '-Wall', '-Wextra', '-Werror', '-shared', '-I'+str(HEADERS),
            HERE/'policy_bridge.cpp', '-o', lib]
    subprocess.run(args, cwd=CACHE, env=env, check=True)
    dll = ct.CDLL(str(lib))
    vec = np.ctypeslib.ndpointer(dtype=np.float32, ndim=1, flags='C_CONTIGUOUS')
    for func in (dll.loco, dll.gaze, dll.arms, dll.ik):
        func.argtypes = [vec, vec]
        func.restype = None
    dll.loco.argtypes = [vec, vec, ct.c_float]
    dll.ik.restype = ct.c_int
    return dll


def locomotion(dll, track):
    env = Loco(track, randomize=False)
    obs, _ = env.reset(seed=10, options={'speed': .34})
    peak = 0.
    action = np.empty(6, np.float32)
    for i in range(800):
        dll.loco(obs, action, min(1., i/80.))
        obs, reward, done, trunc, info = env.step(action)
        peak = max(peak, float(env.data.xpos[env.wheels, 2].max()))
        if done or trunc or env.brake:
            break
    ok = (not (done or trunc or env.brake) and env.axle[0]>.55 and
          peak > {'curb':.070, 'stair':.080}.get(track, 0.))
    return dict(ok=bool(ok), distance_m=float(env.axle[0]), peak_axle_z_m=peak,
                elapsed_s=info['sim_s'], pitch_rad=float(obs[0]), roll_rad=float(obs[1]),
                velocity_m_s=float(obs[4]), command_m_s=float(obs[5]), brake=env.brake)


def gaze(dll):
    env = Gaze(randomize=False)
    obs, _ = env.reset(seed=10)
    action = np.empty(6, np.float32)
    errors = []
    for i in range(50):
        dll.gaze(obs, action)
        obs, reward, done, trunc, info = env.step(action)
        errors.append(float(np.linalg.norm(obs[3:6]-obs[9:])))
        if done or trunc or env.brake:
            break
    avg = float(np.mean(errors[-20:]))
    return dict(ok=not (done or trunc or env.brake) and avg < .06,
                elapsed_s=info['sim_s'], final_pitch_rad=float(obs[4]),
                mean_error_final_400ms_rad=avg, peak_error_rad=max(errors),
                heave_prior_mm=float(action[2]*4))


def arm_commands(dll):
    # Check only contract and finiteness. The carry-bar demonstration uses the
    # explicit closing and lifting commands in baselines.lift.
    env = Arm(randomize=False)
    obs, _ = env.reset(seed=10)
    action = np.empty(8, np.float32)
    peak = 0.
    for _ in range(50):
        dll.arms(obs, action)
        peak = max(peak, float(np.abs(action).max()))
        obs, reward, done, trunc, info = env.step(action)
        if done or trunc:
            break
    return dict(ok=peak <= 1. and not (done or trunc), elapsed_s=info['sim_s'],
                max_abs_action=peak, scope='Bounded 8-channel output and finite rollout only',
                payload_contact_count_final=info['pad_contacts'])


def ik_test(dll):
    rng = np.random.default_rng(195)
    angles = np.empty(6, np.float32)
    maximum = 0.
    for x in rng.uniform(-Gaze.scale, Gaze.scale, (256, 6)).astype(np.float32):
        if dll.ik(x, angles) != 1:
            raise ValueError('Unexpected unreachable IC', x)
        reference = stewart_command(x.astype(float)) - np.deg2rad(4.)
        maximum = max(maximum, float(np.abs(angles-reference).max()))
    return dict(ok=maximum < 1.e-4, max_abs_rad=maximum, poses=256)


def run():
    headers = ['locomotion_policy_runner.h', 'policy_weights_loco.h', 'protocol.h',
               'upper_policy_runner.h', 'stewart_ik.h']
    paths = [HEADERS/h for h in headers]+[HERE/'policy_bridge.cpp', HERE/'policy_test.py', SOURCE]
    digests = {p.relative_to(ROOT).as_posix():sha256(p.read_bytes()).hexdigest() for p in paths}
    dll = compile_policies()
    tests = {'ik': ik_test(dll), 'gaze': gaze(dll), 'arms': arm_commands(dll)}
    for track in ('flat', 'slope', 'curb', 'stair'):
        tests[track] = locomotion(dll, track)
    if any(sha256((ROOT/p).read_bytes()).hexdigest()!=h for p,h in digests.items()):
        raise ValueError('Implementation changed during test, please rerun')
    ok = all(item['ok'] for item in tests.values())
    out = dict(passed=ok, input_sha256=digests, cases=tests,
               scope='Host-compiled C++ policies and CAD IK. Virtual nominal 12.8 V plant. No hardware.')
    (HERE/'policy_results.json').write_text(json.dumps(out, indent=2, allow_nan=False)+'\n', encoding='utf8')
    print(json.dumps(tests, indent=2))
    return ok


if __name__ == '__main__':
    raise SystemExit(int(not run()))
