"""Deterministic test drivers. These are not trained weights or calibrated motor policies."""
import numpy as np


def balance(obs, step):
    pitch, roll, pr, rr, v, cmd, yr, yc = obs[:8]
    adj = np.clip(1.35*roll+.1*rr, -.1, .1)
    ramp = min(1., step/80.)
    turn = .14*(yc-yr)
    base = 4.1*(pitch-.13+.107*ramp)+.56*pr+1.6*v-.68*cmd
    return np.clip(np.array([.6*ramp+adj/.6, -adj/.30, base-turn,
                             .6*ramp-adj/.6, adj/.30, base+turn], np.float32), -.92, .92)


def level(obs):
    goal = obs[9:] - obs[:3]
    # A lower operating height improves loaded conditioning near upright.
    return np.clip(np.array([0., 0., -1., goal[0]/.08, goal[1]/.08,
                             goal[2]/.12], np.float32), -1., 1.)


def lift(env, step):
    target = np.tile([2.37, 0., 1.65, .006], 2)
    if step > 6:
        target[[0, 4]] -= .21
    return (2*(target-env.low)/(env.high-env.low)-1).astype(np.float32)
