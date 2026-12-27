"""Single source of truth for Project ALICE v1.1 Pass 1A v2 (Sculpted Companion Body & Wheeled Legs)."""
from __future__ import annotations

import math
from pathlib import Path

ALICE_ROOT = Path(r"D:\MODELS STORAGE\ALICE")
CACHE_ROOT = ALICE_ROOT / ".cache"
CAD_DIR = ALICE_ROOT / "cad"
SUBASM_DIR = CAD_DIR / "subassemblies"
EXPORT_DIR = CAD_DIR / "exports" / "pass1a_v2_sculpted"
RENDER_DIR = EXPORT_DIR
REPORT_PATH = CAD_DIR / "exports" / "pass1a_verification_report.json"

PELVIS_FCSTD = SUBASM_DIR / "ALICE_Pelvis_And_Legs.FCStd"
TORSO_FCSTD = SUBASM_DIR / "ALICE_Torso_Core.FCStd"
ASSEMBLY_FCSTD = CAD_DIR / "ALICE_Pass1A_Assembly.FCStd"

# ---------------------------------------------------------------------------
# Locked power & COTS dimensions (mm)
# ---------------------------------------------------------------------------
WALL = 3.0
RUN_CLEAR = 0.20          # axial running clearance on moving rotary mates [0.1, 0.5] mm
PIN_FIT_CLEAR = 0.15      # radial clearance pin-to-bore [0.1, 0.5] mm
BOLT_MATE_GAP = 0.05      # rigid bolted face gap (avoids coplanar B-Rep slivers)

# 4S1P LiFePO4 pack (12.8 V nom, 14.6 V max, 10.0 V cutoff, 560 g)
BATT_L, BATT_W, BATT_H = 142.0, 74.0, 38.0
BATT_BAY_L, BATT_BAY_W, BATT_BAY_H = 144.0, 76.0, 40.0

# PCBs (Board 1 horizontal in Pelvis; Board 2 vertical in Torso)
PCB1_L, PCB1_W, PCB1_T = 85.0, 60.0, 1.6
PCB2_W, PCB2_H, PCB2_T = 85.0, 65.0, 1.6
STANDOFF_H, STANDOFF_OD = 5.0, 6.0

# STS3215-12V smart serial bus servo (45.2 x 24.7 x 35.0 mm, 55 g, 30 kg*cm)
SERVO_L, SERVO_W, SERVO_H = 45.2, 24.7, 35.0
SERVO_SPLINE_OFFSET = 11.35
HORN_OD, HORN_T = 20.0, 4.0
PIN_OD = 4.0

# LD19 360-deg Mini-LiDAR (mounted dead-center coaxially in flush obsidian waist band!)
LIDAR_OD, LIDAR_H = 38.5, 34.0
LIDAR_PLANE_Z_IN_BODY = 25.0
LIDAR_X = 0.0

# 2x slim internal aero-ribs carrying 4-wire CAN + Power harness past the optical band
AERO_RIB_THICK = 4.0        # tangential thickness (mm)
AERO_RIB_CHORD = 8.0        # radial depth (mm), strictly inside waist_skirt cavity R=85+!
AERO_RIB_RADIUS = 80.0      # distance from LD19 center (0,0) -> 2*atan(2/80) = 2.86 deg each -> 5.73 deg total!
AERO_RIB_ANGLES_DEG = (158.0, 202.0)  # rear +/-22 deg from straight back (-X)

# Wheel & Link lengths
R_WHEEL = 55.0               # Ø110 mm outer tread diameter
WHEEL_W = 32.0
# Final assembly fork stack, measured from the sagittal plane on the left.
FORK_STACK = (103.9, 112.35, 152., 163.)
GUARD_RADII = (62., 64.6)
GUARD_ANGLES = (-78., 9.)  # standing, measured from +Z towards +X
HUB_ROTOR_OD, HUB_ROTOR_W = 72.0, 26.0
HUB_STATOR_OD, HUB_STATOR_W = 58.0, 20.0
L_FEMUR = 115.0
L_TIBIA = 115.0

# ---------------------------------------------------------------------------
# Pelvis local coordinate system: origin at hip pitch axis center (X=0, Y=0, Z=0)
# Unified continuous egg-capsule profile:
#   Pelvis_Pod spans Z_p = -36.0 .. +36.0 (matte charcoal tapered rounded lower belly)
#   Torso_Core spans Z_t = 0.0 .. 120.0 (Z_p = +36.05 .. +156.05) -> collar Z_stand = 351.05 mm!
# ---------------------------------------------------------------------------
PELVIS_Z_BOT = -36.0
PELVIS_Z_TOP = 36.0
BATT_BAY_X_MIN = -86.0       # 144 mm battery bay inside tapered Pelvis [-86, +58]
BATT_BAY_X_MAX = 58.0        # leaves X = [61, 106] for tucked kickstand STS3215 nose servo

# Hip pitch Y-stack (shifted cleanly outside tapered rounded Pelvis belly b_Y <= 49.0 mm!)
HIP_SERVO_Y0 = 55.0
HIP_SERVO_Y1 = HIP_SERVO_Y0 + SERVO_H          # 90.0
HIP_HORN_Y0 = HIP_SERVO_Y1 + RUN_CLEAR         # 90.2
HIP_HORN_Y1 = HIP_HORN_Y0 + HORN_T             # 94.2
THIGH_OUTER_EAR_Y0 = HIP_HORN_Y1 + RUN_CLEAR   # 94.4
THIGH_OUTER_EAR_Y1 = THIGH_OUTER_EAR_Y0 + 4.0  # 98.4
THIGH_INNER_EAR_Y1 = HIP_SERVO_Y0 - RUN_CLEAR  # 54.8
THIGH_INNER_EAR_Y0 = THIGH_INNER_EAR_Y1 - 4.0  # 50.8

# Knee pitch Y-stack (clears convex Satin Pearl White hip dome Y<=103.5 even at 176.5° fold!)
KNEE_SERVO_Y0 = 64.5
KNEE_SERVO_Y1 = KNEE_SERVO_Y0 + SERVO_H        # 99.5
KNEE_HORN_Y0 = KNEE_SERVO_Y1 + RUN_CLEAR       # 99.7
KNEE_HORN_Y1 = KNEE_HORN_Y0 + HORN_T           # 103.7
SHANK_OUTER_EAR_Y0 = KNEE_HORN_Y1 + RUN_CLEAR  # 103.9
SHANK_OUTER_EAR_Y1 = SHANK_OUTER_EAR_Y0 + 4.0  # 107.9
SHANK_INNER_EAR_Y1 = KNEE_SERVO_Y0 - RUN_CLEAR # 64.3
SHANK_INNER_EAR_Y0 = SHANK_INNER_EAR_Y1 - 4.0  # 60.3

# Tibia & Hub-Wheel Y-stack (Left +Y; outer tire at Y=147.5 -> 295 mm sleek wide stance!)
TIBIA_BEAM_Y0 = 103.9
TIBIA_BEAM_Y_MID = 109.5
TIBIA_BEAM_Y1 = 114.5
STATOR_FLANGE_Y0 = TIBIA_BEAM_Y1 + BOLT_MATE_GAP   # 114.55
STATOR_Y0 = 119.5
STATOR_Y1 = STATOR_Y0 + HUB_STATOR_W               # 139.5
ROTOR_Y0 = 118.5
ROTOR_Y1 = ROTOR_Y0 + HUB_ROTOR_W                  # 144.5
TIRE_Y0 = 115.5
TIRE_Y1 = TIRE_Y0 + WHEEL_W                        # 147.5
WHEEL_CENTER_Y = 0.5 * (TIRE_Y0 + TIRE_Y1)         # 131.5
WHEEL_CAP_Y0 = ROTOR_Y1 + RUN_CLEAR                # 144.7
WHEEL_CAP_Y1 = WHEEL_CAP_Y0 + 2.8                  # 147.5

# Kickstand servo & fork geometry (tucked cleanly inside sculpted Pelvis front nose)
KICK_PIVOT_X = 93.0
KICK_PIVOT_Z = -20.0
KICK_SERVO_X0 = KICK_PIVOT_X - (SERVO_L - SERVO_SPLINE_OFFSET)  # 59.15 (clears battery bay +58!)
KICK_SERVO_X1 = KICK_PIVOT_X + SERVO_SPLINE_OFFSET              # 104.35
KICK_SERVO_Y_HALF = SERVO_H / 2.0                               # 17.50
KICK_SERVO_Z0 = KICK_PIVOT_Z - SERVO_W / 2.0                    # -32.35
KICK_SERVO_Z1 = KICK_PIVOT_Z + SERVO_W / 2.0                    # -7.65
KICK_ARM_Y0 = KICK_SERVO_Y_HALF + RUN_CLEAR + HORN_T + RUN_CLEAR  # 21.90
KICK_ARM_Y1 = KICK_ARM_Y0 + 4.0                                 # 25.90
KICK_FOOT_HALF_Y = 36.0
KICK_DOGLEG_X = 21.0
KICK_ARM_H = 7.0
KICK_PAD_EXTRA = 3.5
KICK_PARK_ANGLE_DEG = 8.0
_q_park = math.radians(-KICK_PARK_ANGLE_DEG)
KICK_LEG_LEN = (150.0 + KICK_PIVOT_Z - KICK_DOGLEG_X * math.sin(_q_park)) / math.cos(_q_park)

# Torso local coordinate system: z_torso = 0 rests 0.05 mm above Pelvis waist lip
TORSO_Z_BASE = PELVIS_Z_TOP + BOLT_MATE_GAP   # 36.05 mm above hip axis
TORSO_HEIGHT = 120.0                          # top collar rim at Z_p = 156.05 (Z_stand = 351.05 mm)
OPTICAL_BAND_Z0 = 22.0
OPTICAL_BAND_Z1 = 36.0                        # 14 mm flush glossy obsidian 360-deg optical band
LIDAR_Z0 = 1.90                               # LD19 (34 mm tall) spans Z=1.95..35.95 -> clear of torso floor 36.0!
SHOULDER_BOSS_Z = 88.0
SHOULDER_BOSS_X = 4.0
SHOULDER_BOSS_Y = 93.2                        # blended onto ~Ø192 mm egg shoulder

# Planned Pass 1B vertical stack for full-robot height verification
PASS1B_NECK_HEAD_STAND_MM = 169.0             # -> 520.05 mm standing
PASS1B_NECK_HEAD_FOLD_MM = 135.0              # -> 339.05 mm folded (<= 340.0 mm)

# Unified smooth egg-capsule meridian profiles (a_X, b_Y, z_local)
# Pelvis Pod (matte charcoal, Z_p = -36..+36): stadium-oval belly enclosing battery & kickstand, tapering smoothly into waist!
PELVIS_SECTIONS = [
    (74.0, 34.0, -36.0),
    (98.0, 46.5, -31.0),
    (110.0, 49.0, -18.0),
    (111.0, 49.0, -2.0),
    (106.0, 49.0, 14.0),
    (96.0, 50.5, 28.0),
    (90.5, 55.0, 33.0),
    (89.0, 86.0, 36.0),   # Wait: hip_servo ends at Z_p=33.85! Flaring smoothly ABOVE Z_p=34.0 avoids ANY hip servo overlap!
]
# Corrected waist flare sits strictly ABOVE hip_servo (Z_p = 34.2..36.0)
# Continuous C1-like Pelvis-to-Waist curve: rear/front X tapers smoothly into a_X=92.0 at Z_p=36.0
# with ZERO horizontal shelf ledge! Lower belly still encloses 142x74x38 mm battery & kickstand servo cleanly.
PELVIS_LOWER_SECTIONS = [
    (96.0,  46.0, -36.0),
    (107.0, 48.2, -31.0),
    (110.5, 49.0, -18.0),
    (110.5, 49.0,  -2.0),
    (106.5, 49.0,  12.0),
    (101.0, 49.0,  25.0),
    (94.5,  50.0,  33.0),
    (92.0,  58.0,  36.0),
]

# Continuous Torso Egg Profile (Z_torso = 0..120, max OD = 192 mm at Z_torso=62!)
# Matte Charcoal base flares gently with continuous slope (NO flat horizontal step shelf!) into flush 14 mm obsidian visor.
TORSO_BASE_SECTIONS = [
    (92.0, 74.0,  0.0),
    (92.0, 84.0,  7.0),
    (92.0, 90.0, 14.0),
    (92.0, 93.0, 22.0),
]
TORSO_UPPER_SECTIONS = [
    (92.0, 93.0, 36.0),
    (93.5, 94.5, 44.0),
    (95.0, 96.0, 62.0),   # max OD = 192.0 mm!
    (90.5, 92.0, 86.0),
    (78.0, 79.5, 106.0),
    (66.5, 68.0, 120.0),  # rounded collar lip surrounding recessed charcoal Stewart dish
]
TORSO_UPPER_INNER_SECTIONS = [
    (89.0, 90.0, 39.0),
    (90.5, 91.5, 44.0),
    (92.0, 93.0, 62.0),
    (87.5, 89.0, 86.0),
    (75.0, 76.5, 105.0),
    (61.6, 63.1, 113.2),
    (61.6, 63.1, 121.0),
]

# ---------------------------------------------------------------------------
# Kinematics: planar 2-link IK (knee bends rearward -X)
# ---------------------------------------------------------------------------
def forward_leg_fk(q_hip_deg: float, q_knee_deg: float, L1: float = L_FEMUR, L2: float = L_TIBIA):
    th1 = math.radians(q_hip_deg)
    th12 = math.radians(q_hip_deg + q_knee_deg)
    kx = -L1 * math.sin(th1)
    kz = -L1 * math.cos(th1)
    ax = kx - L2 * math.sin(th12)
    az = kz - L2 * math.cos(th12)
    return (kx, kz), (ax, az)


def solve_leg_ik(dx: float, dz: float, L1: float = L_FEMUR, L2: float = L_TIBIA,
                 knee_rear: bool = True) -> tuple[float, float]:
    r_sq = dx * dx + dz * dz
    r = math.sqrt(r_sq)
    if r >= L1 + L2 - 1e-3 or r <= abs(L1 - L2) + 1e-3:
        raise ValueError(f"Unreachable wheel target ({dx}, {dz}), r={r:.2f}")
    cos_q2 = max(-1.0, min(1.0, (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)))
    q2 = -math.acos(cos_q2) if knee_rear else math.acos(cos_q2)
    base = math.atan2(-dx, -dz)
    phi = math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
    q1_deg = (math.degrees(base - phi) + 180.0) % 360.0 - 180.0
    q2_deg = math.degrees(q2)
    if knee_rear:
        kx = -L1 * math.sin(math.radians(q1_deg))
        if kx > 0.0:
            q2 = math.acos(cos_q2)
            phi = math.atan2(L2 * math.sin(q2), L1 + L2 * math.cos(q2))
            q1_deg = (math.degrees(base - phi) + 180.0) % 360.0 - 180.0
            q2_deg = math.degrees(q2)
    (_, _), (ax, az) = forward_leg_fk(q1_deg, q2_deg, L1, L2)
    if math.hypot(ax - dx, az - dz) > 1e-4:
        raise RuntimeError(f"IK self-check failed for ({dx}, {dz}): got ({ax:.4f}, {az:.4f})")
    return q1_deg, q2_deg


def kickstand_retract_angle_deg() -> float:
    return 90.0


def build_poses() -> dict[str, dict]:
    hip_z_stand = 195.0
    qh_s, qk_s = solve_leg_ik(0.0, R_WHEEL - hip_z_stand)

    hip_z_park = 150.0
    qh_p, qk_p = solve_leg_ik(-30.0, R_WHEEL - hip_z_park)

    hip_z_slope = 195.0
    qh_sl, qk_sl = solve_leg_ik(0.0, (R_WHEEL + 60.0) - hip_z_slope)
    qh_sr, qk_sr = solve_leg_ik(0.0, (R_WHEEL - 40.0) - hip_z_slope)

    hip_z_fold = 48.0
    qh_f, qk_f = solve_leg_ik(0.0, R_WHEEL - hip_z_fold)

    return {
        "standing_roam": {
            "label": "Standing Roam (520 mm-class, kickstand tucked)",
            "hip_z": hip_z_stand,
            "q_hip_L": qh_s, "q_knee_L": qk_s,
            "q_hip_R": qh_s, "q_knee_R": qk_s,
            "q_kick": "retracted",
        },
        "parked_0w_kickstand": {
            "label": "Parked 0-Watt (kickstand deployed, 4-pt support)",
            "hip_z": hip_z_park,
            "q_hip_L": qh_p, "q_knee_L": qk_p,
            "q_hip_R": qh_p, "q_knee_R": qk_p,
            "q_kick": -KICK_PARK_ANGLE_DEG,
        },
        "slope_leveling_max": {
            "label": "Max Differential Slope Leveling (L -60 mm, R +40 mm)",
            "hip_z": hip_z_slope,
            "q_hip_L": qh_sl, "q_knee_L": qk_sl,
            "q_hip_R": qh_sr, "q_knee_R": qk_sr,
            "q_kick": "retracted",
        },
        "fold_to_carry": {
            "label": "Fold-to-Carry Crouch (147 mm leg collapse, <= 340 mm pod)",
            "hip_z": hip_z_fold,
            "q_hip_L": qh_f, "q_knee_L": qk_f,
            "q_hip_R": qh_f, "q_knee_R": qk_f,
            "q_kick": "retracted",
        },
    }


# ---------------------------------------------------------------------------
# Strict 3-Tone Companion Palette ONLY (+ Soft Warm Amber LED accent!)
#   Satin Pearl White #F2F4F7 | Matte Charcoal #23272E | Glossy Obsidian #0F1319 | Soft Amber #FFB347
#   Zero teal and zero bright red anywhere!
# ---------------------------------------------------------------------------
def _hex(h: str, a: float = 1.0) -> tuple[float, float, float, float]:
    h = h.lstrip("#")
    return (int(h[0:2], 16) / 255.0, int(h[2:4], 16) / 255.0, int(h[4:6], 16) / 255.0, a)


COLORS = {
    # Primary 3-tone exterior companion palette
    "pearl_white":   _hex("#F2F4F7", 1.0),
    "pearl_rear":    _hex("#ECEFF4", 1.0),  # virtually identical satin white rear service shell
    "charcoal":      _hex("#23272E", 1.0),
    "charcoal_soft": _hex("#2D323B", 1.0),  # subtle tone step for door/tire/fender/dish
    "obsidian":      _hex("#0F1319", 0.72), # glossy translucent smoked 360° LiDAR visor
    "obsidian_solid":_hex("#0F1319", 1.0),  # solid glossy obsidian for ToF windows & LD19 body
    "obsidian_smoked":_hex("#0F1319", .38), # visualization of transmissive OLED cover
    "amber_led":     _hex("#FFB347", 0.94), # flush tummy Heartbeat & Hunger LED inlay
    "cyan_oled":     _hex("#38BDF8", 0.98), # Face Style 2 animated OLED eye glow
    "silver_metal":  _hex("#D0D7DE", 1.0),  # gleaming 6x Stewart tie-rods & spring cores
    # Internal-only engineering COTS colors (hidden under cowlings; visible in cutaway)
    "horn_alum":     (0.79, 0.82, 0.86, 1.0),
    "pin_brass":     (0.84, 0.67, 0.25, 1.0),
    "bearing_steel": (0.86, 0.89, 0.93, 1.0),
    "stator_copper": (0.74, 0.43, 0.19, 1.0),
    "battery_pack":  (0.16, 0.34, 0.56, 1.0),
    "pcb_dark":      (0.11, 0.26, 0.20, 1.0),
}
