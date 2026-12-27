"""Gravity-loaded MODE_FOLD_TO_CARRY regression. Run with python -B -m rl_training.envs.fold."""
from itertools import combinations
import hashlib
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from cad import stewart_ik as ik

XML = ROOT / "rl_training/alice_23dof.xml"
AUDIT = ROOT / "cad/exports/gate1_final/gate1_zero_gap_freeze_audit.json"
RESULTS = Path(__file__).with_name("fold_results.json")


def cad_targets():
    audit = json.loads(AUDIT.read_bytes())
    pose = audit["six_modes"]["fold_to_carry_pod"]
    if not (pose["passed"] and audit["loop_travel"]["passed"] and not pose["clashes"]["collisions"]):
        raise ValueError("Missing collision-free CAD fold")
    knees, antenna = {}, {}
    for side in "LR":
        angles = audit["loop_travel"]["legs"][side]["angles_deg"]
        knees[side] = float(np.deg2rad(angles["standing_neutral"] - angles["fold_to_carry_pod"]))
        antenna[side] = audit["antenna_motion"]["sides"]["antenna_" + side]["motion"][-1]["angle_rad"]
    return knees, antenna, pose["balance"]["height_mm"]


def bind_knees(model):
    """Use the CAD differential because MJCF's neutral is already flexed."""
    knees, _, _ = cad_targets()
    for side, angle in knees.items():
        model.joint("knee_pitch_" + side).range[0] = angle
    return model


def load_model():
    return bind_knees(mj.MjModel.from_xml_path(str(XML)))


def crank_angles(heave_mm):
    arms = ik.solve_stewart_ik(heave_z=heave_mm)["B"] - ik.HORN_ORIGINS
    return np.arctan2(arms[:, 2], (arms * ik.W_ZERO).sum(axis=1))


class FoldController:
    """Three seconds to fold, two to settle. A virtual carry grip resists rotation only."""
    def __init__(self, model, data):
        m, d = self.m, self.d = model, data
        mj.mj_resetData(m, d)
        mj.mj_forward(m, d)
        self.ticks = 0
        self.q = m.jnt_qposadr[m.actuator_trnid[:, 0]]
        self.v = m.jnt_dofadr[m.actuator_trnid[:, 0]]
        self.target = np.zeros(m.nu)
        self.kp = np.empty(m.nu)
        self.kd = np.empty(m.nu)
        knees, antenna, self.cad_height = cad_targets()
        self.cranks = [m.actuator(f"drive_stewart_{i}").id for i in range(1, 7)]
        self.target[self.cranks] = crank_angles(-18) - crank_angles(0)
        for side, knee in knees.items():
            if abs(m.joint("knee_pitch_" + side).range[0] - knee) > 1e-9:
                raise ValueError("Use load_model() for the CAD knee range")
            for joint, value in (("knee_pitch", knee), ("hip_pitch", -knee/2),
                                 ("wheel", -knee/2), ("antenna", antenna[side])):
                self.target[m.actuator(f"drive_{joint}_{side}").id] = value
        gains = {"hip": (120, 1.1), "knee": (130, 1.15), "wheel": (.1, .02),
                 "kickstand": (30, .45), "gripper": (100, .5), "stewart": (10, .075),
                 "antenna": (.8, .005), "shoulder": (30, .5), "elbow": (30, .5)}
        for i, j in enumerate(m.actuator_trnid[:, 0]):
            self.kp[i], self.kd[i] = gains[m.joint(j).name.split("_")[0]]
        first = m.joint("stewart_1").dofadr[0]
        last = m.joint("passive_head_rotation").dofadr[0] + 3
        self.passive = np.setdiff1d(np.arange(first, last), self.v[self.cranks])
        self.weights = -m.body("pelvis").subtreemass[0] * m.opt.gravity[2] / 2
        self.wheels = [m.body(f"wheel_{s}_body").id for s in "LR"]
        self.jac = np.empty((3, m.nv))

    def command(self, target, velocity, head_quat=None):
        """Targets in actuator order, optional head attitude wxyz in the torso frame.

        Sets motor torques and the virtual grip moment. Caller steps physics.
        """
        m, d = self.m, self.d
        tau = (d.qfrc_bias[self.v] + self.kp * (target - d.qpos[self.q])
               + self.kd * (velocity - d.qvel[self.v]) + m.dof_damping[self.v] * velocity)
        # Wheel reactions support all weight. Gravity feed-forward via virtual work.
        for wheel in self.wheels:
            mj.mj_jacBody(m, d, self.jac, None, wheel)
            tau -= self.jac[2, self.v] * self.weights
        # Resolve the passive platform's gravity and leveling demand through the six
        # ball constraints. Apply only the corresponding crank motor torques.
        J = d.efc_J.reshape(-1, m.nv)[d.efc_type == mj.mjtConstraint.mjCNSTR_EQUALITY]
        demand = d.qfrc_bias[self.passive].copy()
        head = d.joint("passive_head_rotation")
        error = np.empty(3)
        if head_quat is None:
            error[:] = -2 * head.qpos[1:]
        else:
            mj.mju_subQuat(error, np.asarray(head_quat, dtype=float), head.qpos)
        demand[-3:] += 10 * error - .15 * head.qvel
        reactions = np.linalg.lstsq(J[:, self.passive].T, demand, rcond=None)[0]
        tau[self.cranks] -= J[:, self.v[self.cranks]].T @ reactions
        d.ctrl[:] = np.clip(tau, *m.actuator_ctrlrange.T)
        # Off-axis COM in carry mode requires a moment. No imposed heave, translation
        # forces, reset of poses/velocities, or direct forcing of the head.
        d.qfrc_applied[3:6] = d.qfrc_bias[3:6] - 400 * d.qpos[4:7] - 4 * d.qvel[3:6]

    def step(self):
        t = min(1., self.ticks * self.m.opt.timestep / 3)
        self.command(self.target * t**3 * (10 + t * (-15 + 6*t)),
                     self.target * 10 * t**2 * (1-t)**2)
        mj.mj_step(self.m, self.d)
        self.ticks += 1
        return self.ticks * self.m.opt.timestep >= 5


def envelope(m, d):
    """Transform every visual vertex. Also report standing cable proxy floor errors."""
    extents = {}
    for i in np.flatnonzero(m.geom_type == mj.mjtGeom.mjGEOM_MESH):
        k = m.geom_dataid[i]
        start = m.mesh_vertadr[k]
        vertices = m.mesh_vert[start:start + m.mesh_vertnum[k]]
        z = 1000 * (vertices @ d.geom_xmat[i, 6:9] + d.geom_xpos[i, 2])
        extents[m.geom(i).name] = (float(z.min()), float(z.max()))
    top = max(extents, key=lambda name: extents[name][1])
    below = {name: lo for name, (lo, _) in extents.items() if lo < -.2}
    wheels = [m.geom(f"contact_wheel_{s}_body_{i}").id for i, s in enumerate("LR")]
    # Include the exact cylindrical tire support below the tessellated tread.
    floor = min(d.geom_xpos[i, 2] - m.geom_size[i, 0] * np.linalg.norm(d.geom_xmat[i, 6:8])
                - m.geom_size[i, 1] * abs(d.geom_xmat[i, 8]) for i in wheels)
    return extents[top][1], top, float(floor * 1000), below


def verify():
    m = load_model()
    d = mj.MjData(m)
    fold = FoldController(m, d)
    # Gate 1 masks are robot/world only. Direct narrow-phase queries ignore masks.
    geoms = np.flatnonzero((m.geom_bodyid != 0) & ((m.geom_contype | m.geom_conaffinity) != 0))
    pairs = [(int(i), int(j)) for i, j in combinations(geoms, 2)
             if m.geom_bodyid[i] != m.geom_bodyid[j]]
    contact_count = warnings = 0
    nearest = np.inf
    peak_moment = 0.
    heights, undeformed, speeds = [], [], []
    while True:
        done = fold.step()
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            raise FloatingPointError("Nonfinite fold state")
        warnings += int(d.warning.number.sum())
        peak_moment = max(peak_moment, float(np.linalg.norm(d.qfrc_applied[3:6])))
        # Refresh positions at the integrated state, including the last timestep.
        mj.mj_forward(m, d)
        contact_count += sum(int(all(m.geom_bodyid[c.geom])) for c in d.contact)
        for i, j in pairs:
            gap = mj.mj_geomDistance(m, d, i, j, .1, None)
            nearest = min(nearest, gap)
            contact_count += int(gap <= 0)
        if d.time >= 4 and fold.ticks % 25 == 0:
            z, top, floor, below = envelope(m, d)
            heights.append(z)
            undeformed.append(z - floor)
            speeds.append(float(np.max(abs(d.qvel))))
        if done:
            break
    knees = {s: float(d.joint("knee_pitch_" + s).qpos[0]) for s in "LR"}
    return dict(mode="MODE_FOLD_TO_CARRY", solver=mj.__version__,
                source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                mjcf_sha256=hashlib.sha256(XML.read_bytes()).hexdigest(),
                audit_sha256=hashlib.sha256(AUDIT.read_bytes()).hexdigest(),
                gravity_m_s2=m.opt.gravity.tolist(), dt_s=m.opt.timestep, ticks=fold.ticks,
                support="Virtual carry grip resists rotation only. Wheels support all weight.",
                peak_grip_moment_Nm=peak_moment, warnings=warnings, knee_lower_rad=cad_targets()[0],
                settled_knee_rad=knees, CAD_mm=fold.cad_height, highest_mesh=top,
                folded_z_height_mm=max(heights), settled_span_mm=float(np.ptp(heights)),
                wheel_tangent_height_mm=max(undeformed), settled_samples=len(heights),
                max_settled_joint_speed_SI=max(speeds), self_collisions=contact_count,
                tested_pairs_per_tick=len(pairs), min_gap_mm=nearest*1000,
                collision_scope="All distinct-body MJCF collision primitives by signed distance, plus solver contacts. Not full B-Rep.",
                visuals=m.nmesh, below_floor_visual_only_mm=below,
                measurement="Floor-to-highest transformed mesh vertex. Wheel tangent removes soft contact compression. Frozen standing cable visuals do not deform like CAD looms.")


def test_fold():
    result = verify()
    valid = (result["warnings"] == result["self_collisions"] == 0
             and result["tested_pairs_per_tick"] > 0 and result["settled_samples"] >= 20
             and result["folded_z_height_mm"] <= 340 and result["wheel_tangent_height_mm"] <= 340
             and abs(result["wheel_tangent_height_mm"] - result["CAD_mm"]) < .2
             and result["settled_span_mm"] < .05 and result["max_settled_joint_speed_SI"] < .005
             and all(abs(result["knee_lower_rad"][s] - result["settled_knee_rad"][s]) < 1e-4 for s in "LR"))
    result["passed"] = valid
    RESULTS.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if not valid:
        raise AssertionError(result)


if __name__ == "__main__":
    test_fold()
    print(RESULTS.read_text(encoding="utf-8"))
