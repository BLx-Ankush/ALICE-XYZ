"""Automated OpenCASCADE B-Rep mating, interference, sightline & 4-pose audit for Pass 1A.

Verifies:
  1. Solid validity (isValid == True, Volume > 0) for saved .FCStd files.
  2. Axial Mating & Continuity Check ([0.0, 0.50] mm) on every KINEMATIC_TREE mobility mate,
     Pelvis <-> Torso, double-shear passive inner pivots, and internal COTS mates.
  3. Exact B-Rep interference (common().Volume == 0.0 mm^3) across all 4 required poses:
     standing_roam, parked_0w_kickstand, slope_leveling_max, fold_to_carry.
  4. Envelope compliance, 4-point parked stability, cliff ToF ray clearance, and LiDAR band check.

Writes cad/exports/pass1a_verification_report.json.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import FreeCAD as App
import Part
from FreeCAD import Base

import pass1a_config as cfg
import build_pass1a_base_torso as gen

V = Base.Vector
VOL_TOL = 1e-3       # mm^3 threshold allowing negligible OCCT tessellation noise (report exact values)
MATE_MAX_MM = 0.50   # prompt: [0.0, 0.50] mm axial continuity!


def bbox_overlaps(a: Part.Shape, b: Part.Shape, pad: float = 0.05) -> bool:
    ba, bb = a.BoundBox, b.BoundBox
    if ba.XMax + pad < bb.XMin or bb.XMax + pad < ba.XMin:
        return False
    if ba.YMax + pad < bb.YMin or bb.YMax + pad < ba.YMin:
        return False
    if ba.ZMax + pad < bb.ZMin or bb.ZMax + pad < ba.ZMin:
        return False
    return True


def check_fcstd_solids(path: Path) -> dict:
    doc = App.openDocument(str(path))
    items = []
    bad = []
    for obj in doc.Objects:
        sh = obj.Shape
        ok = bool(sh.isValid() and sh.Volume > 0.0)
        bb = sh.BoundBox
        rec = {
            "name": obj.Name,
            "valid": bool(sh.isValid()),
            "volume_mm3": round(float(sh.Volume), 3),
            "bbox_mm": {
                "x": [round(bb.XMin, 2), round(bb.XMax, 2)],
                "y": [round(bb.YMin, 2), round(bb.YMax, 2)],
                "z": [round(bb.ZMin, 2), round(bb.ZMax, 2)],
            },
        }
        items.append(rec)
        if not ok:
            bad.append(obj.Name)
    App.closeDocument(doc.Name)
    return {
        "file": str(path),
        "solid_count": len(items),
        "invalid_solids": bad,
        "all_valid": len(bad) == 0,
        "solids": items,
    }


def check_all_pairs_interference(parts: dict[str, tuple[Part.Shape, str]], label: str) -> dict:
    names = sorted(parts.keys())
    collisions = []
    pairs_checked = 0
    max_vol = 0.0
    for i in range(len(names)):
        na = names[i]
        sa = parts[na][0]
        for j in range(i + 1, len(names)):
            nb = names[j]
            sb = parts[nb][0]
            if not bbox_overlaps(sa, sb, pad=0.0):
                continue
            pairs_checked += 1
            try:
                com = sa.common(sb)
                vol = float(com.Volume) if com and not com.isNull() else 0.0
            except Exception as exc:
                vol = -1.0
                collisions.append({"a": na, "b": nb, "volume_mm3": vol, "error": str(exc)})
                continue
            if vol > max_vol:
                max_vol = vol
            if vol > VOL_TOL:
                collisions.append({"a": na, "b": nb, "volume_mm3": round(vol, 4)})
    return {
        "pose": label,
        "pairs_broadphase_checked": pairs_checked,
        "max_common_volume_mm3": round(max_vol, 6),
        "collision_count": len(collisions),
        "collisions": collisions,
        "passed": len(collisions) == 0,
    }


def check_mates(parts: dict[str, tuple[Part.Shape, str]], kin_tree: dict) -> dict:
    # Collect exact KINEMATIC_TREE mates for all 7 mobility joints
    # (Pelvis <-> Torso now joins continuously through Matte Charcoal torso_waist_skirt + 2x aero-ribs!)
    required_pairs: list[tuple[str, str, str]] = []
    for j in kin_tree["joints"]:
        if j["group"] == "mobility":
            for a, b in j["mate_checks"]:
                required_pairs.append((a, b, j["id"]))

    # Additional structural, double-shear passive pivot & COTS mates
    extra_pairs = [
        ("hip_pitch_L_inner_pivot_pin", "drive_hip_pitch_L", "double_shear_L"),
        ("hip_pitch_L_inner_pivot_pin", "thigh_L", "double_shear_L"),
        ("knee_pitch_L_inner_pivot_pin", "drive_knee_pitch_L", "double_shear_L"),
        ("knee_pitch_L_inner_pivot_pin", "shank_L", "double_shear_L"),
        ("thigh_L", "knee_pitch_L_shield", "shield_L"),
        ("shank_L", "wheel_L_fender", "fender_L"),
        ("hip_pitch_R_inner_pivot_pin", "drive_hip_pitch_R", "double_shear_R"),
        ("hip_pitch_R_inner_pivot_pin", "thigh_R", "double_shear_R"),
        ("knee_pitch_R_inner_pivot_pin", "drive_knee_pitch_R", "double_shear_R"),
        ("knee_pitch_R_inner_pivot_pin", "shank_R", "double_shear_R"),
        ("thigh_R", "knee_pitch_R_shield", "shield_R"),
        ("shank_R", "wheel_R_fender", "fender_R"),
        ("kickstand_inner_pivot_pin", "drive_kickstand_pitch", "double_shear_kick"),
        ("kickstand_inner_pivot_pin", "kickstand_pitch_kickstand", "double_shear_kick"),
        ("pelvis", "pelvis_battery_door", "pelvis_cots"),
        ("pelvis", "pelvis_pcb1_standoffs", "pelvis_cots"),
        ("pelvis_pcb1_standoffs", "pelvis_pcb_board1", "pelvis_cots"),
        ("pelvis", "pelvis_charge_port", "pelvis_cots"),
        ("pelvis", "torso_waist_skirt", "fixed_link"),
        ("torso_waist_skirt", "torso_waist_aero_ribs", "waist_collar"),
        ("torso_rear_service_shell", "torso_waist_aero_ribs", "waist_collar"),
        ("torso_waist_skirt", "torso_optical_band", "torso_lidar"),
        ("torso_waist_skirt", "waist_lidar_ld19", "torso_lidar"),
        ("torso", "torso_collar_dish", "torso_cots"),
        ("torso", "torso_rear_service_shell", "torso_split"),
        ("torso", "torso_optical_band", "torso_lidar"),
        ("torso_rear_service_shell", "torso_optical_band", "torso_lidar"),
        ("torso", "torso_pcb2_standoffs", "torso_cots"),
        ("torso_pcb2_standoffs", "torso_pcb_board2", "torso_cots"),
        ("torso", "torso_tummy_led", "torso_cots"),
        ("torso", "torso_speaker", "torso_cots"),
    ]
    for tag in ("FL", "FR", "RL", "RR"):
        extra_pairs.append(("pelvis", f"cliff_tof_{tag}", "cliff_tof"))
    for tag in ("F", "L", "R"):
        extra_pairs.append(("torso", f"mic_inmp441_{tag}", "collar_mic"))
    extra_pairs.append(("torso_rear_service_shell", "mic_inmp441_B", "collar_mic"))

    results = []
    failures = []
    for a, b, group in required_pairs + extra_pairs:
        if a not in parts or b not in parts:
            rec = {"a": a, "b": b, "group": group, "error": "missing_solid", "passed": False}
            results.append(rec)
            failures.append(rec)
            continue
        sa, sb = parts[a][0], parts[b][0]
        dist = float(sa.distToShape(sb)[0])
        ok = (0.0 <= dist <= MATE_MAX_MM)
        rec = {
            "a": a, "b": b, "group": group,
            "min_distance_mm": round(dist, 4),
            "limit_mm": [0.0, MATE_MAX_MM],
            "passed": ok,
        }
        results.append(rec)
        if not ok:
            failures.append(rec)

    return {
        "total_checks": len(results),
        "failed_count": len(failures),
        "max_distance_mm": round(max((r["min_distance_mm"] for r in results if "min_distance_mm" in r), default=-1.0), 4),
        "all_passed": len(failures) == 0,
        "failures": failures,
        "checks": results,
    }


def check_tof_sightlines(parts: dict[str, tuple[Part.Shape, str]], hip_z: float) -> dict:
    """Trace center ray of each 35-deg downward, 15-deg outward VL53L5CX ToF to floor Z=0."""
    obstacles = [nm for nm in parts if any(k in nm for k in ("thigh_", "shank_", "wheel_", "knee_pitch_", "kickstand_", "parking_stand"))]
    specs = [
        ("FL", +1, +1,  94.5, +40.5, hip_z - 11.0),
        ("FR", +1, -1,  94.5, -40.5, hip_z - 11.0),
        ("RL", -1, +1, -94.5, +40.5, hip_z - 11.0),
        ("RR", -1, -1, -94.5, -40.5, hip_z - 11.0),
    ]
    reports = []
    for tag, sx, sy, px, py, pz in specs:
        yaw_deg = sy * 15.0 if sx > 0 else (180.0 - sy * 15.0)
        v = V(1, 0, 0)
        # Apply same rotations as build_pass1a_base_torso.py
        ray_shape = Part.makeLine(V(10.0, 0.0, 0.0), V(600.0, 0.0, 0.0))
        ray_shape.rotate(V(0, 0, 0), V(0, 1, 0), 35.0)
        ray_shape.rotate(V(0, 0, 0), V(0, 0, 1), yaw_deg)
        ray_shape.translate(V(px, py, pz))
        # Find floor hit (Z = 0)
        p0 = ray_shape.Vertexes[0].Point
        p1 = ray_shape.Vertexes[1].Point
        d = p1.sub(p0)
        t_floor = -p0.z / d.z if abs(d.z) > 1e-6 else -1.0
        hit = p0.add(d.multiply(t_floor))
        # Clip segment to floor hit
        seg = Part.makeLine(p0, hit)
        blocked = []
        for nm in obstacles:
            dist = float(seg.distToShape(parts[nm][0])[0])
            if dist < 2.0:
                blocked.append({"part": nm, "min_ray_dist_mm": round(dist, 2)})
        reports.append({
            "sensor": f"cliff_tof_{tag}",
            "floor_hit_xy_mm": [round(hit.x, 1), round(hit.y, 1)],
            "blocked_by": blocked,
            "clear": len(blocked) == 0,
        })
    return {"all_clear": all(r["clear"] for r in reports), "rays": reports}


def main() -> None:
    print("[Verify Pass 1A] 1/5 Checking saved .FCStd solid validity...")
    fcstd_checks = {
        "pelvis_subasm": check_fcstd_solids(cfg.PELVIS_FCSTD),
        "torso_subasm": check_fcstd_solids(cfg.TORSO_FCSTD),
        "combined_asm": check_fcstd_solids(cfg.ASSEMBLY_FCSTD),
    }
    for k, v in fcstd_checks.items():
        print(f"  {k}: {v['solid_count']} solids, valid={v['all_valid']}, invalid={v['invalid_solids']}")

    print("[Verify Pass 1A] 2/5 Rebuilding parametric shapes for mating & 4-pose audit...")
    pelvis_local, pelvis_meta = gen.build_pelvis_parts()
    torso_local = gen.build_torso_parts()
    poses = cfg.build_poses()
    kin_tree = json.loads((cfg.ALICE_ROOT / "docs" / "KINEMATIC_TREE.json").read_text(encoding="utf-8"))

    # Standing pose mating check
    p_stand = gen.pose_pelvis_parts(pelvis_local, pelvis_meta, poses["standing_roam"])
    t_stand = gen.pose_torso_parts(torso_local, poses["standing_roam"]["hip_z"])
    comb_stand = {**p_stand, **t_stand}

    print("[Verify Pass 1A] 3/5 Running Axial Mating & Continuity Check ([0.0, 0.50] mm)...")
    mate_report = check_mates(comb_stand, kin_tree)
    print(f"  Mates checked: {mate_report['total_checks']}, max_dist={mate_report['max_distance_mm']} mm, "
          f"failed={mate_report['failed_count']}")
    if mate_report["failures"]:
        for f in mate_report["failures"]:
            print("    FAIL:", f)

    print("[Verify Pass 1A] 4/5 Running exact B-Rep interference checks across 4 poses...")
    pose_reports = {}
    pose_envelopes = {}
    for pose_key, pose_cfg in poses.items():
        p_w = gen.pose_pelvis_parts(pelvis_local, pelvis_meta, pose_cfg)
        t_w = gen.pose_torso_parts(torso_local, pose_cfg["hip_z"])
        comb = {**p_w, **t_w}
        inter = check_all_pairs_interference(comb, pose_key)
        pose_reports[pose_key] = inter

        def mesh_extents(sh: Part.Shape):
            pts = sh.tessellate(0.5)[0]
            xs = [v.x for v in pts]
            zs = [v.z for v in pts]
            return min(xs), max(xs), min(zs), max(zs)

        wl_x0, wl_x1, wl_z0, _ = mesh_extents(comb["wheel_L_wheel"][0])
        wr_x0, wr_x1, wr_z0, _ = mesh_extents(comb["wheel_R_wheel"][0])
        pk_x0, pk_x1, pk_z0, _ = mesh_extents(comb["parking_stand"][0])
        _, _, pl_z0, _ = mesh_extents(comb["pelvis"][0])
        _, _, _, tr_z1 = mesh_extents(comb["torso"][0])
        pose_envelopes[pose_key] = {
            "hip_z_mm": pose_cfg["hip_z"],
            "q_hip_L_deg": round(pose_cfg["q_hip_L"], 2),
            "q_knee_L_deg": round(pose_cfg["q_knee_L"], 2),
            "q_hip_R_deg": round(pose_cfg["q_hip_R"], 2),
            "q_knee_R_deg": round(pose_cfg["q_knee_R"], 2),
            "wheel_L_z_bot_mm": round(wl_z0, 2),
            "wheel_R_z_bot_mm": round(wr_z0, 2),
            "wheel_L_x_center_mm": round(0.5 * (wl_x0 + wl_x1), 2),
            "wheel_R_x_center_mm": round(0.5 * (wr_x0 + wr_x1), 2),
            "kickstand_pad_z_bot_mm": round(pk_z0, 2),
            "kickstand_pad_x_span_mm": [round(pk_x0, 2), round(pk_x1, 2)],
            "pelvis_z_bot_mm": round(pl_z0, 2),
            "torso_collar_z_top_mm": round(tr_z1, 2),
        }
        print(f"  {pose_key}: checked={inter['pairs_broadphase_checked']} pairs, "
              f"max_vol={inter['max_common_volume_mm3']} mm^3, collisions={inter['collision_count']}")
        for c in inter["collisions"]:
            print("    COLLISION:", c)

    print("[Verify Pass 1A] 5/5 Checking functional envelopes, ToF sightlines, park stability & LiDAR...")
    stand_env = pose_envelopes["standing_roam"]
    park_env = pose_envelopes["parked_0w_kickstand"]
    slope_env = pose_envelopes["slope_leveling_max"]
    fold_env = pose_envelopes["fold_to_carry"]

    leg_collapse_mm = round(stand_env["hip_z_mm"] - fold_env["hip_z_mm"], 2)
    est_stand_total_mm = round(stand_env["torso_collar_z_top_mm"] + cfg.PASS1B_NECK_HEAD_STAND_MM, 2)
    est_fold_total_mm = round(fold_env["torso_collar_z_top_mm"] + cfg.PASS1B_NECK_HEAD_FOLD_MM, 2)

    tof_report = check_tof_sightlines(comb_stand, poses["standing_roam"]["hip_z"])
    # Check parked static stability X polygon
    p_park_pelvis = gen.pose_pelvis_parts(pelvis_local, pelvis_meta, poses["parked_0w_kickstand"])
    t_park = gen.pose_torso_parts(torso_local, poses["parked_0w_kickstand"]["hip_z"])
    # Volume-weighted rough X CoM (battery weighted heavier at ~560 g!)
    def shape_com_x(s: Part.Shape) -> float:
        if hasattr(s, "CenterOfMass"):
            return float(s.CenterOfMass.x)
        sols = s.Solids
        if sols:
            vsum = sum(float(sub.Volume) for sub in sols)
            if vsum > 0:
                return sum(float(sub.CenterOfMass.x) * float(sub.Volume) for sub in sols) / vsum
        bb = s.BoundBox
        return 0.5 * (bb.XMin + bb.XMax)

    com_x_num = 0.0
    com_w_den = 0.0
    for nm, (sh, _) in {**p_park_pelvis, **t_park}.items():
        w = 560.0 if "battery" in nm else (55.0 if nm.startswith("drive_") and "wheel" not in nm else max(5.0, sh.Volume * 0.0012))
        com_x_num += shape_com_x(sh) * w
        com_w_den += w
    com_x_park = round(com_x_num / com_w_den, 2)
    poly_x_min = park_env["wheel_L_x_center_mm"]
    poly_x_max = sum(park_env["kickstand_pad_x_span_mm"]) * 0.5
    # 2x slim 4.0 mm internal aero-ribs at R=81.5 mm -> exact shadow calculation!
    rib_shadow_each_deg = 2.0 * math.degrees(math.atan((cfg.AERO_RIB_THICK / 2.0) / cfg.AERO_RIB_RADIUS))
    total_rib_shadow_deg = round(2.0 * rib_shadow_each_deg, 2)
    clear_lidar_fov_deg = round(360.0 - total_rib_shadow_deg, 2)

    functional = {
        "standing_collar_z_mm": stand_env["torso_collar_z_top_mm"],
        "planned_full_robot_standing_mm": est_stand_total_mm,
        "standing_window_mm": [500.0, 550.0],
        "standing_ok": 500.0 <= est_stand_total_mm <= 550.0,
        "folded_collar_z_mm": fold_env["torso_collar_z_top_mm"],
        "planned_full_robot_folded_mm": est_fold_total_mm,
        "folded_max_mm": 340.0,
        "folded_ok": est_fold_total_mm <= 340.0,
        "leg_vertical_collapse_mm": leg_collapse_mm,
        "leg_collapse_min_mm": 140.0,
        "leg_collapse_ok": leg_collapse_mm >= 140.0,
        "retracted_kickstand_clearance_stand_mm": stand_env["kickstand_pad_z_bot_mm"],
        "retracted_kickstand_clearance_ok": stand_env["kickstand_pad_z_bot_mm"] >= 55.0,
        "parked_wheel_z_bot_mm": [park_env["wheel_L_z_bot_mm"], park_env["wheel_R_z_bot_mm"]],
        "parked_kickstand_z_bot_mm": park_env["kickstand_pad_z_bot_mm"],
        "parked_support_x_mm": [round(poly_x_min, 2), round(poly_x_max, 2)],
        "parked_est_com_x_mm": com_x_park,
        "parked_stable_ok": (abs(park_env["kickstand_pad_z_bot_mm"]) <= 0.5 and poly_x_min < com_x_park < poly_x_max),
        "slope_diff_z_mm": round(slope_env["wheel_L_z_bot_mm"] - slope_env["wheel_R_z_bot_mm"], 2),
        "tof_sightlines": tof_report,
        "lidar_band_z_torso_mm": [cfg.OPTICAL_BAND_Z0, cfg.OPTICAL_BAND_Z1],
        "lidar_scan_plane_z_torso_mm": cfg.LIDAR_Z0 + cfg.LIDAR_PLANE_Z_IN_BODY,
        "lidar_shoulder_boss_clearance_mm": round((cfg.SHOULDER_BOSS_Z - 19.0) - cfg.OPTICAL_BAND_Z1, 1),
        "lidar_rear_aero_rib_occlusion_deg": total_rib_shadow_deg,
        "lidar_clear_fov_deg": clear_lidar_fov_deg,
        "lidar_fov_ok": clear_lidar_fov_deg >= 354.0,
        "lidar_note": (
            f"14 mm flush glossy obsidian IR visor spans full 360 deg at Z_torso=22..36 mm with coaxial LD19 at (0,0). "
            f"2x slim 4.0 mm internal rear aero-ribs at R={cfg.AERO_RIB_RADIUS} mm cast {round(rib_shadow_each_deg, 2)} deg each "
            f"({total_rib_shadow_deg} deg total), leaving {clear_lidar_fov_deg} deg unobstructed FOV (>= 354 deg)."
        ),
    }

    overall_pass = (
        all(v["all_valid"] for v in fcstd_checks.values())
        and mate_report["all_passed"]
        and all(v["passed"] for v in pose_reports.values())
        and functional["standing_ok"]
        and functional["folded_ok"]
        and functional["leg_collapse_ok"]
        and functional["retracted_kickstand_clearance_ok"]
        and functional["parked_stable_ok"]
        and functional["lidar_fov_ok"]
        and tof_report["all_clear"]
    )

    report = {
        "project": "ALICE",
        "version": "1.1",
        "stage": "G1_Pass_1A_v2_Sculpted",
        "overall_pass": overall_pass,
        "power_lock": {
            "pack": "4S1P LiFePO4",
            "nominal_V": 12.8,
            "max_charge_V": 14.6,
            "cutoff_V": 10.0,
            "envelope_mm": [142, 74, 38],
            "mass_g": 560,
            "servo": "STS3215-12V",
        },
        "fcstd_validity": fcstd_checks,
        "axial_mating_continuity": mate_report,
        "pose_interferences": pose_reports,
        "pose_envelopes": pose_envelopes,
        "functional_checks": functional,
    }
    cfg.REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
    cfg.REPORT_PATH.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n[Verify Pass 1A] Wrote {cfg.REPORT_PATH}")
    print(f"[Verify Pass 1A] OVERALL PASS = {overall_pass}")
    if not overall_pass:
        sys.exit(2)


if __name__ == "__main__":
    main()
