"""Exact closed-form 6-DOF rotary Stewart Platform inverse kinematics & Jacobian check.

All coordinates inside solve_stewart_ik() are in TORSO-LOCAL millimeters:
  - Torso top collar rim sits at Z_torso = 120.0 mm (Z_world_stand = 351.05 mm, Z_world_fold = 204.05 mm)
  - 6 compact rotary base servos sit inside the recessed Matte Charcoal collar bowl (R_BASE = 36.6 mm, Z_S = 114.5 mm)
  - Shaft axis u_i points radially outward (cos psi_i, sin psi_i, 0); horn sweeps in vertical tangential plane
  - Neutral standing open daylight neck gap = 44.0 mm (head frame origin at Z_torso = 164.0 mm!)
  - Fold-to-Carry retracted heave = -18.0 mm (head frame origin at Z_torso = 146.0 mm -> total pod <= 340 mm!)
"""
from __future__ import annotations

import math
import numpy as np

# ---------------------------------------------------------------------------
# Stewart platform geometry constants (mm, deg)
# ---------------------------------------------------------------------------
COLLAR_RIM_Z_TORSO = 120.0
R_BASE = 36.6                  # servo shaft center circle inside recessed Ø118 mm collar bowl
Z_SERVO_SHAFT = 114.5          # hidden cleanly below collar rim 120.0 mm (above Board 2 Z<=107!)
L_HORN = 22.0                  # rotary aluminum servo horn length
R_PLAT = 38.0                  # upper ball-joint circle underneath head_plate (tapered elegant truss!)
Z_PLAT_LOCAL = -8.0           # 5.5 mm from the underside to each upper bearing center
BALL_OFFSET = 8.1             # axial offset of horn-tip ball from the shaft reference plane
NEUTRAL_GAP_MM = 44.0          # open clear daylight air gap in Neutral Standing Pose!
Z_PLATE_NEUTRAL = COLLAR_RIM_Z_TORSO + NEUTRAL_GAP_MM   # 164.0 mm (torso-local)

# Symmetric 3-pair spacing; outward-fanning horns keep rods away from collar rim & drop Jacobian cond!
BASE_ANGLES_DEG = [42.0, 78.0, 162.0, 198.0, 282.0, 318.0]
PLAT_ANGLES_DEG = [14.0, 106.0, 134.0, 226.0, 254.0, 346.0]
HORN_TANGENT_SIGN = [-1.0, +1.0, -1.0, +1.0, -1.0, +1.0]


def _base_geometry():
    S = np.zeros((6, 3))
    U = np.zeros((6, 3))
    W = np.zeros((6, 3))
    P0 = np.zeros((6, 3))
    for i in range(6):
        pb = math.radians(BASE_ANGLES_DEG[i])
        pp = math.radians(PLAT_ANGLES_DEG[i])
        S[i] = [R_BASE * math.cos(pb), R_BASE * math.sin(pb), Z_SERVO_SHAFT]
        U[i] = [math.cos(pb), math.sin(pb), 0.0]
        W[i] = HORN_TANGENT_SIGN[i] * np.array([-math.sin(pb), math.cos(pb), 0.0])
        P0[i] = [R_PLAT * math.cos(pp), R_PLAT * math.sin(pp), Z_PLAT_LOCAL]
    return S, U, W, P0


S_BASE, U_AXIS, W_ZERO, P_LOCAL = _base_geometry()

# The ball rotates around the shaft line in an offset plane. Use that same
# center for neutral sizing, inverse kinematics and the velocity Jacobian.
HORN_ORIGINS = S_BASE + BALL_OFFSET * U_AXIS
_B_NEUT = HORN_ORIGINS + L_HORN * (math.cos(math.radians(-4.0)) * W_ZERO + math.sin(math.radians(-4.0)) * np.array([0.0, 0.0, 1.0]))
_P_NEUT = P_LOCAL + np.array([0.0, 0.0, Z_PLATE_NEUTRAL])
L_ROD = float(np.mean(np.linalg.norm(_P_NEUT - _B_NEUT, axis=1)))
_L_ROD_SPREAD = float(np.ptp(np.linalg.norm(_P_NEUT - _B_NEUT, axis=1)))
assert _L_ROD_SPREAD < 1e-6, f"Asymmetric neutral Stewart geometry! spread={_L_ROD_SPREAD}"


def rpy_matrix(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Right-handed rotation matrix R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    r, p, y = map(math.radians, (roll_deg, pitch_deg, yaw_deg))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def solve_stewart_ik(surge_x: float = 0.0, sway_y: float = 0.0, heave_z: float = 0.0,
                     roll_deg: float = 0.0, pitch_deg: float = 0.0, yaw_deg: float = 0.0) -> dict:
    """Exact closed-form rotary IK for head_plate pose relative to torso-local Neutral frame.

    Returns dict with:
      alphas_deg (6,), B (6,3) lower ball centers, P (6,3) upper ball centers,
      t (3,) plate origin in torso-local, R (3,3), rod_err_max_mm, jacobian_rank, cond.
    """
    t = np.array([surge_x, sway_y, Z_PLATE_NEUTRAL + heave_z], dtype=float)
    R = rpy_matrix(roll_deg, pitch_deg, yaw_deg)
    ez = np.array([0.0, 0.0, 1.0])

    P = (R @ P_LOCAL.T).T + t
    B = np.zeros((6, 3))
    alphas = np.zeros(6)
    errs = np.zeros(6)

    for i in range(6):
        d = P[i] - HORN_ORIGINS[i]
        a = 2.0 * L_HORN * float(np.dot(d, ez))
        b = 2.0 * L_HORN * float(np.dot(d, W_ZERO[i]))
        c = float(np.dot(d, d)) + L_HORN * L_HORN - L_ROD * L_ROD
        denom = math.hypot(a, b)
        ratio = c / denom
        if abs(ratio) > 0.9999:
            raise ValueError(f"Stewart leg {i+1} unreachable for pose "
                             f"(xyz=({surge_x},{sway_y},{heave_z}), rpy=({roll_deg},{pitch_deg},{yaw_deg})): ratio={ratio:.4f}")
        phi = math.atan2(a, b)
        delta = math.acos(ratio)
        # Pick branch keeping horn pointing outward (cos(alpha) largest, i.e., closest to neutral alpha=0)
        cand = [phi - delta, phi + delta]
        cand_w = [(ang + math.pi) % (2.0 * math.pi) - math.pi for ang in cand]
        alpha = min(cand_w, key=lambda x: abs(x))
        if abs(math.degrees(alpha)) > 75.0:
            raise ValueError(f"Stewart leg {i+1} exceeds +/-75 deg travel: {math.degrees(alpha):.2f} deg")
        alphas[i] = alpha
        B[i] = HORN_ORIGINS[i] + L_HORN * (math.cos(alpha) * W_ZERO[i] + math.sin(alpha) * ez)
        errs[i] = abs(float(np.linalg.norm(P[i] - B[i])) - L_ROD)

    # Analytical 6x6 velocity Jacobian mapping [v_x,v_y,v_z,w_x,w_y,w_z] -> [alpha_dot_1..6]
    J = np.zeros((6, 6))
    for i in range(6):
        l_vec = P[i] - B[i]
        l_hat = l_vec / np.linalg.norm(l_vec)
        r_p = P[i] - t
        h_tan = L_HORN * (-math.sin(alphas[i]) * W_ZERO[i] + math.cos(alphas[i]) * ez)
        denom_i = float(np.dot(l_hat, h_tan))
        if abs(denom_i) < 1e-6:
            J[i, :] = np.nan
        else:
            J[i, :3] = l_hat / denom_i
            J[i, 3:] = np.cross(r_p, l_hat) / denom_i
    rank = int(np.linalg.matrix_rank(J)) if np.all(np.isfinite(J)) else 0
    cond = float(np.linalg.cond(J)) if rank == 6 else float("inf")

    return {
        "alphas_deg": [round(math.degrees(x), 3) for x in alphas],
        "B": B,
        "P": P,
        "S": S_BASE.copy(),
        "t": t,
        "R": R,
        "L_ROD": L_ROD,
        "rod_err_max_mm": float(np.max(errs)),
        "jacobian_rank": rank,
        "jacobian_cond": round(cond, 2),
    }


def build_pass1b_poses() -> dict[str, dict]:
    """Five required Pass 1B Part 1 verification poses (base 7 DOF + Stewart 6 DOF + 2 antennas)."""
    import pass1a_config as cfg
    p1a = cfg.build_poses()

    # For slope_horizon_level: base legs differential-leveled + chassis pitched +12 deg (or simulated ramp pitch)
    # and Stewart counter-pitches -12 deg so head visor stays 0.0 deg level with horizon!
    slope_body_pitch_deg = 12.0

    return {
        "standing_neutral": {
            "label": "Neutral Standing Lifted (~44 mm open neck, ~526 mm total)",
            "base": p1a["standing_roam"],
            "body_pitch_deg": 0.0,
            "stewart": dict(surge_x=0.0, sway_y=0.0, heave_z=0.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0),
            "ant_L_back_deg": 20.0, "ant_L_out_deg": 18.0,
            "ant_R_back_deg": 20.0, "ant_R_out_deg": 18.0,
            "eye_mood": "neutral",
        },
        "excited_high_lift": {
            "label": "Excited High Lift (heave +14 mm, pitch -6 deg)",
            "base": p1a["standing_roam"],
            "body_pitch_deg": 0.0,
            "stewart": dict(surge_x=0.0, sway_y=0.0, heave_z=14.0, roll_deg=0.0, pitch_deg=-6.0, yaw_deg=0.0),
            "ant_L_back_deg": 4.0, "ant_L_out_deg": 12.0,
            "ant_R_back_deg": 4.0, "ant_R_out_deg": 12.0,
            "eye_mood": "excited",
        },
        "curious_head_tilt": {
            "label": "Curious Puppy Tilt (roll +18, pitch +8, yaw +22, sway +10 mm)",
            "base": p1a["standing_roam"],
            "body_pitch_deg": 0.0,
            "stewart": dict(surge_x=0.0, sway_y=10.0, heave_z=2.0, roll_deg=18.0, pitch_deg=8.0, yaw_deg=22.0),
            "ant_L_back_deg": 10.0, "ant_L_out_deg": 14.0,
            "ant_R_back_deg": 42.0, "ant_R_out_deg": 26.0,
            "eye_mood": "curious",
        },
        "slope_horizon_level": {
            "label": "Slope Horizon Level (body pitched +12 deg -> head 0.0 deg level)",
            "base": p1a["slope_leveling_max"],
            "body_pitch_deg": slope_body_pitch_deg,
            "stewart": dict(surge_x=0.0, sway_y=0.0, heave_z=2.0, roll_deg=0.0, pitch_deg=-slope_body_pitch_deg, yaw_deg=0.0),
            "ant_L_back_deg": 20.0, "ant_L_out_deg": 18.0,
            "ant_R_back_deg": 20.0, "ant_R_out_deg": 18.0,
            "eye_mood": "neutral",
        },
        "fold_to_carry_pod": {
            "label": "Fold-to-Carry Pod (heave -18 mm, antennas folded <= 340 mm)",
            "base": p1a["fold_to_carry"],
            "body_pitch_deg": 0.0,
            "stewart": dict(surge_x=0.0, sway_y=0.0, heave_z=-18.0, roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0),
            "ant_L_back_deg": 89.0, "ant_L_out_deg": 18.0,
            "ant_R_back_deg": 89.0, "ant_R_out_deg": 18.0,
            "eye_mood": "sleepy",
        },
    }


if __name__ == "__main__":
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    print(f"Stewart L_ROD = {L_ROD:.4f} mm (R_BASE={R_BASE}, R_PLAT={R_PLAT}, L_HORN={L_HORN}, gap={NEUTRAL_GAP_MM})")
    for k, pose in build_pass1b_poses().items():
        sol = solve_stewart_ik(**pose["stewart"])
        print(f"  {k:22s} alphas={sol['alphas_deg']} err={sol['rod_err_max_mm']:.2e} mm "
              f"rank={sol['jacobian_rank']} cond={sol['jacobian_cond']}")
