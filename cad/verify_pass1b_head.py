"""Automated OpenCASCADE B-Rep audit for ALICE v1.1 Pass 1B Part 1 (15 Active DOFs, 5 Poses).

Verifies:
  1. Valid watertight solids across all 4 .FCStd files.
  2. Axial Mating & Continuity Check ([0.0, 0.50] mm, captured bearings, seats <= 0.01 mm) across all 15 active DOFs:
     7 mobility + 6 Stewart chains (servo -> horn -> pin -> ball_base -> tie_rod -> ball_head -> head_plate)
     + 2 active spring antennas + fixed mounts & COTS.
  3. Exact B-Rep interference (0.0 mm^3, tol <= 1e-3 mm^3) across all 5 poses:
     standing_neutral, excited_high_lift, curious_head_tilt, slope_horizon_level, fold_to_carry_pod.
  4. Stewart IK exact closure (< 1e-6 mm) & Jacobian rank == 6 across all 5 poses.
  5. Standing height in [500, 550] mm (~525 mm), folded pod <= 340.0 mm, >= 354° LiDAR FOV, 4/4 clear ToFs.

Writes cad/exports/pass1b_part1_verification_report.json.
"""
from __future__ import annotations

import FreeCAD as App
import json
import math
import sys
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import Part
from FreeCAD import Base

import pass1a_config as cfg
import build_pass1a_base_torso as p1a
import stewart_ik as sik
import build_pass1b_head as p1b

V = Base.Vector
VOL_TOL = 1e-3
MATE_MAX_MM = 0.50
REPORT_1B = cfg.CAD_DIR / "exports" / "pass1b_part1_verification_report.json"


def bbox_overlaps(a: Part.Shape, b: Part.Shape) -> bool:
    ba, bb = a.BoundBox, b.BoundBox
    return not (ba.XMax < bb.XMin or bb.XMax < ba.XMin or
                ba.YMax < bb.YMin or bb.YMax < ba.YMin or
                ba.ZMax < bb.ZMin or bb.ZMax < ba.ZMin)


def check_fcstd(path: Path) -> dict:
    doc = App.openDocument(str(path))
    bad = [o.Name for o in doc.Objects if not (o.Shape.isValid() and o.Shape.Volume > 0.0)]
    count = len(doc.Objects)
    App.closeDocument(doc.Name)
    return {"file": str(path), "solid_count": count, "invalid_solids": bad, "all_valid": len(bad) == 0}


def check_interferences(parts: dict[str, tuple[Part.Shape, str]], label: str) -> dict:
    names = sorted(parts.keys())
    cols = []
    checked = 0
    max_vol = rod_max = cable_max = 0.0
    for i in range(len(names)):
        na, sa = names[i], parts[names[i]][0]
        for j in range(i + 1, len(names)):
            nb, sb = names[j], parts[names[j]][0]
            if not bbox_overlaps(sa, sb):
                continue
            checked += 1
            try:
                com = sa.common(sb)
                vol = float(com.Volume) if com and not com.isNull() else 0.0
            except Exception as exc:
                cols.append({"a": na, "b": nb, "volume_mm3": -1.0, "error": str(exc)})
                continue
            if not math.isfinite(vol) or vol < -VOL_TOL:
                cols.append({"a": na, "b": nb, "error": "invalid intersection volume"})
                continue
            if na.endswith("_tie_rod") or nb.endswith("_tie_rod"):
                rod_max = max(rod_max, vol)
            if "stewart_umbilical" in (na, nb):
                cable_max = max(cable_max, vol)
            if vol > max_vol:
                max_vol = vol
            if vol > VOL_TOL:
                cols.append({"a": na, "b": nb, "volume_mm3": round(vol, 4)})
    return {
        "pose": label, "pairs_broadphase_checked": checked,
        "max_rod_overlap_mm3": rod_max, "max_cable_overlap_mm3": cable_max,
        "max_common_volume_mm3": round(max_vol, 6),
        "collision_count": len(cols), "collisions": cols, "passed": len(cols) == 0,
    }


def check_all_mates(parts: dict[str, tuple[Part.Shape, str]], kin_tree: dict, shield_parent="thigh",
                    extra_pairs=(), measure=None) -> dict:
    pairs: list[tuple[str, str, str, float]] = []
    for j in kin_tree["joints"]:
        if j["group"] == "mobility":
            for a, b in j["mate_checks"]:
                pairs.append((a, b, j["id"], MATE_MAX_MM))
        elif j["group"] == "neck_head":
            for a, b in j["mate_checks"]:
                if a == "torso_ring":
                    a = "torso_collar_dish"
                # These interfaces are replaced by the physical capture and
                # anchor tests below for every pose, including fused lugs.
                if "ball_" in a or "ball_" in b or b.endswith("_linkage_pin") and j["kind"] == "parallel_leg":
                    continue
                pairs.append((a, b, j["id"], MATE_MAX_MM))

    extras = [
        ("pelvis", "pelvis_battery_door", "pelvis_cots", MATE_MAX_MM),
        ("pelvis", "pelvis_pcb1_standoffs", "pelvis_cots", MATE_MAX_MM),
        ("pelvis_pcb1_standoffs", "pelvis_pcb_board1", "pelvis_cots", MATE_MAX_MM),
        ("pelvis", "pelvis_charge_port", "pelvis_cots", MATE_MAX_MM),
        ("pelvis", "torso_waist_skirt", "waist_collar", MATE_MAX_MM),
        ("torso_waist_skirt", "torso_waist_aero_ribs", "waist_collar", MATE_MAX_MM),
        ("torso_rear_service_shell", "torso_waist_aero_ribs", "waist_collar", MATE_MAX_MM),
        ("torso_waist_skirt", "torso_optical_band", "torso_lidar", MATE_MAX_MM),
        ("torso_waist_skirt", "waist_lidar_ld19", "torso_lidar", MATE_MAX_MM),
        ("torso", "torso_optical_band", "torso_lidar", MATE_MAX_MM),
        ("torso_rear_service_shell", "torso_optical_band", "torso_lidar", MATE_MAX_MM),
        ("torso", "torso_pcb2_standoffs", "torso_cots", MATE_MAX_MM),
        ("torso_pcb2_standoffs", "torso_pcb_board2", "torso_cots", MATE_MAX_MM),
        ("torso", "torso_collar_dish", "torso_cots", MATE_MAX_MM),
        ("torso", "torso_rear_service_shell", "torso_split", MATE_MAX_MM),
        ("torso", "torso_tummy_led", "torso_cots", MATE_MAX_MM),
        ("torso", "torso_speaker", "torso_cots", MATE_MAX_MM),
        ("torso_collar_dish", "stewart_grommet", "stewart_umbilical", .01),
        ("stewart_grommet", "stewart_umbilical", "stewart_umbilical", MATE_MAX_MM),
        ("head_plate", "head", "head_mount", .01),
        ("head_plate", "stewart_umbilical", "stewart_umbilical", MATE_MAX_MM),
        ("head", "head_rear_cap", "head_split", MATE_MAX_MM),
        ("head", "head_visor", "head_cots", MATE_MAX_MM),
        ("head_visor", "head_eye_L", "head_cots", MATE_MAX_MM),
        ("head_visor", "head_eye_R", "head_cots", MATE_MAX_MM),
        ("head", "head_touch_crown", "head_cots", MATE_MAX_MM),
        ("head", "head_imu", "head_cots", MATE_MAX_MM),
        ("thigh_L", "knee_pitch_L_servo_cowl", "knee_cowl", MATE_MAX_MM),
        ("thigh_R", "knee_pitch_R_servo_cowl", "knee_cowl", MATE_MAX_MM),
        (shield_parent+"_L", "knee_pitch_L_shield", "shield_L", MATE_MAX_MM),
        (shield_parent+"_R", "knee_pitch_R_shield", "shield_R", MATE_MAX_MM),
        ("shank_L", "wheel_L_fender", "fender_L", MATE_MAX_MM),
        ("shank_R", "wheel_R_fender", "fender_R", MATE_MAX_MM),
    ]
    for side in ("L", "R"):
        extras += [
            (f"hip_pitch_{side}_inner_pivot_pin", f"drive_hip_pitch_{side}", f"double_shear_{side}", MATE_MAX_MM),
            (f"hip_pitch_{side}_inner_pivot_pin", f"thigh_{side}", f"double_shear_{side}", MATE_MAX_MM),
            (f"knee_pitch_{side}_inner_pivot_pin", f"drive_knee_pitch_{side}", f"double_shear_{side}", MATE_MAX_MM),
            (f"knee_pitch_{side}_inner_pivot_pin", f"shank_{side}", f"double_shear_{side}", MATE_MAX_MM),
        ]
    for tag in ("FL", "FR", "RL", "RR"):
        extras.append(("pelvis", f"cliff_tof_{tag}", "cliff_tof", MATE_MAX_MM))
    for tag in ("F", "L", "R"):
        extras.append(("torso", f"mic_inmp441_{tag}", "collar_mic", MATE_MAX_MM))
    extras.append(("torso_rear_service_shell", "mic_inmp441_B", "collar_mic", MATE_MAX_MM))

    results, failures = [], []
    for a, b, grp, lim in pairs + extras + list(extra_pairs):
        if a not in parts or b not in parts:
            rec = {"a": a, "b": b, "group": grp, "error": "missing_solid", "passed": False}
            results.append(rec); failures.append(rec); continue
        dist = float(measure(a,b) if measure else parts[a][0].distToShape(parts[b][0])[0])
        ok = (0.0 <= dist <= lim)
        rec = {"a": a, "b": b, "group": grp, "min_distance_mm": round(dist, 4), "limit_mm": [0.0, lim], "passed": ok}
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


def require(ok, message):
    if not ok:
        raise ValueError(message)


def bearing_face(shape, target, radius):
    faces = [f for f in shape.Faces if isinstance(f.Surface, Part.Sphere)
             and abs(f.Surface.Radius-radius) < 1e-5]
    require(faces, f"Missing R{radius} spherical face")
    return min(faces, key=lambda f: (f.Surface.Center-target).Length)


def audit_end(parts, tag, end, target, test_limits=False):
    """Measure actual analytic faces, independently of the builder's eye frames."""
    def solid(name):
        sh = parts[name][0]
        require(len(sh.Solids) == 1 and sh.isValid() and sh.Volume > 0, f"Invalid/disconnected {name}")
        return sh

    lower = end == "base"
    anchor = solid(tag+"_horn" if lower else "head_plate")  # plate includes all six fused lugs
    stud = solid(tag+("_linkage_pin" if lower else "_upper_stud"))
    ball = solid(f"{tag}_ball_{end}")
    nut = solid(f"{tag}_nut_{end}")
    rod = solid(tag+"_tie_rod")
    seat = bearing_face(ball, target, 2.50)
    bore = bearing_face(rod, target, 2.65)
    c = seat.Surface.Center
    offset = max((c-target).Length, (bore.Surface.Center-c).Length,
                 (bore.Surface.Center-target).Length, (bore.CenterOfMass-c).Length)
    require(offset <= 0.02, f"Off-center ball or socket by {offset:.5f} mm")
    # Full spherical zone bounded by two intact circular lips. An open hook,
    # drilled cylinder or a pair of opposed tips fails even with a centered bore.
    lips = [e for e in bore.Edges if isinstance(e.Curve, Part.Circle) and e.isClosed()
            and 2.0 < e.Curve.Radius < 2.50]
    require(len(lips) == 2, "Missing closed retaining lips")
    width = (lips[0].Curve.Location-lips[1].Curve.Location).Length
    require(width > 2 and abs(bore.Area-2*math.pi*2.65*width) < 1e-4,
            "Incomplete spherical retaining band")
    eyes = [f for f in rod.Faces if isinstance(f.Surface, Part.Cylinder)
            and abs(f.Surface.Radius-3.60) < 1e-5]
    require(len(eyes) == 2, "Expected two OD 7.2 eyes on one rod")
    eye = min(eyes, key=lambda f: (f.CenterOfMass-c).Length)
    axis = eye.Surface.Axis
    require(abs(eye.ParameterRange[3]-eye.ParameterRange[2]-3.4) < 1e-5, "Eye width")
    require(abs(axis.dot(lips[0].Curve.Axis)) > .99999, "Skewed housing")
    # A ring of material must surround the center in the swivel plane.
    x = axis.cross(V(0, 0, 1) if abs(axis.z) < .9 else V(1, 0, 0))
    x.normalize()
    y = axis.cross(x)
    for j in range(12):
        theta = j*math.pi/6
        r = x*math.cos(theta) + y*math.sin(theta)
        require(rod.isInside(c+r*3.1, 1e-6, False), "Unwrapped socket quadrant")
    require(any(isinstance(f.Surface, Part.Cylinder) and abs(f.Surface.Radius-2.) < 1e-5
                and f.Area > 300 for f in rod.Faces), "Missing 4 mm rod shaft")

    holes = [f.Surface for f in ball.Faces if isinstance(f.Surface, Part.Cylinder)
             and abs(f.Surface.Radius-1.25) < 1e-5]
    require(len(holes) == 1, "Missing M2.5 through bore")
    u = holes[0].Axis
    if (nut.Solids[0].CenterOfMass-c).dot(u) < 0:
        u = -u
    require((holes[0].Center-c).cross(u).Length < .01, "Off-axis ball bore")
    swing = math.degrees(math.acos(min(1., abs(u.dot(axis)))))
    require(swing <= 26., f"Swivel exceeds design cone at {swing:.3f} deg")
    # Verify uninterrupted engagement through the anchor, race and entire nut.
    probe = Part.makeCylinder(1.24, 13.3, c-u*7.2, u)
    require(abs(probe.Volume-probe.common(stud).Volume) <= VOL_TOL, "Short or discontinuous stud")
    # Inspect the actual seat, not just a nearby surface on the horn/plate.
    for z, radius, sh, label in ((-4.65, 1.8, anchor, "tapped lug/horn"),
                                   (-4.55, 1.8, stud, "shoulder"), (4.5, 2., nut, "hex nut")):
        radial = u.cross(axis.cross(u))
        if radial.Length < .01:
            radial = u.cross(V(0, 0, 1))
        radial.normalize()
        for v in (radial, -radial, u.cross(radial), -u.cross(radial)):
            require(sh.isInside(c+u*z+v*radius, 1e-6, False), f"Missing {label} seat")
    # Minimum distance to a through-shank alone cannot establish clamping.
    # Require coincident bearing planes on both sides of every axial interface.
    def axial_plane(sh, z):
        point = c+u*z
        planes = [f for f in sh.Faces if isinstance(f.Surface, Part.Plane)
                  and abs(f.Surface.Axis.dot(u)) > .999999 and f.Area > .5
                  and (f.CenterOfMass-point).Length < 3.5]
        require(planes, f"Missing seat plane at {z}")
        return min(((f.CenterOfMass-point).dot(u) for f in planes), key=abs)

    gaps = {label: a.distToShape(b)[0] for label, a, b in (
        ("anchor_stud", anchor, stud), ("stud_ball", stud, ball),
        ("ball_nut", ball, nut), ("stud_nut", stud, nut))}
    for label, a, b, z in (("shoulder", anchor, stud, -4.6), ("inner_flat", stud, ball, -2.05),
                           ("outer_flat", ball, nut, 2.05)):
        za, zb = axial_plane(a, z), axial_plane(b, z)
        require(max(abs(za), abs(zb)) <= .01, f"Misplaced axial seat {label}")
        gaps[label] = abs(za-zb)
    require(all(0 <= d <= .01 for d in gaps.values()), f"Unseated hardware {gaps}")
    if test_limits:
        # Isolate the local end including its neck and shaft. Sweep toward
        # both stops in the rod plane without dragging the opposite bearing.
        tip = rod.common(Part.makeSphere(9., c))
        require(len(tip.Solids) == 1, "Missing swivel specimen")
        if axis.dot(u) < 0:
            axis = -axis
        rotation = App.Rotation(axis, u)
        aligned = App.Placement(V(), rotation, c)
        tip.Placement = aligned.multiply(tip.Placement)
        pivot = u.cross(tip.Solids[0].CenterOfMass-c)
        for angle in (-26., 26.):
            moved = tip.copy()
            moved.rotate(c, pivot, angle)
            for obs_name, obstacle in zip(("anchor", "stud", "ball", "nut"), (anchor, stud, ball, nut)):
                volume = abs(moved.common(obstacle).Volume)
                require(volume <= VOL_TOL,
                        f"Local interference at {angle} degrees with {obs_name} ({volume:.6g} mm3)")
    return {"limit_angles_tested_deg": [-26, 26] if test_limits else [], "center_error_mm": offset, "radial_clearance_mm": bore.Surface.Radius-seat.Surface.Radius,
            "swivel_deg": swing, "seat_gaps_mm": gaps}


def check_neck(parts, sol, pose):
    pitch = sik.rpy_matrix(0, pose.get("body_pitch_deg", 0.), 0)
    hip = pose["base"]["hip_z"]

    def world(p):
        return p1b.np_to_vec(pitch @ (p+cfg.TORSO_Z_BASE*p1b.Z) + [0, 0, hip])

    ends, failures = {}, {}
    for i in range(6):
        tag = f"stewart_{i+1}"
        for end, key in (("base", "B"), ("head", "P")):
            name = tag+"_"+end
            try:
                ends[name] = audit_end(parts, tag, end, world(sol[key][i]),
                                       test_limits=pose["eye_mood"] == "neutral" and not pose["body_pitch_deg"])
            except Exception as exc:
                failures[name] = str(exc)
    try:
        tube = parts["stewart_umbilical"][0]
        path = p1b.cable_path(sol)
        require(len(tube.Solids) == 1 and tube.isValid(), "Invalid sweep")
        require(abs(path.Length-70.5) < .001, "Cable length changed")
        require(abs(tube.Volume/(math.pi*3.75**2)-path.Length) < .002, "Incorrect swept tube volume")
        for pt, normal in (([0., 0., 108.5], [0., 0., 1.]),
                           (sol["t"]-1.2*sol["R"][:, 2], sol["R"][:, 2])):
            require(any(isinstance(f.Surface, Part.Plane) and (f.CenterOfMass-world(pt)).Length < .001
                        and abs(f.Area-math.pi*3.75**2) < .001
                        and abs(f.Surface.Axis.dot(p1b.np_to_vec(pitch @ normal))) > .999999
                        for f in tube.Faces), "Wrong cable termination or tangent")
    except Exception as exc:
        failures["umbilical"] = str(exc)
    return {"passed": not failures, "joints": ends, "failures": failures,
            "cable_length_mm": path.Length if "umbilical" not in failures else None}


def check_crown(parts, sol, pose):
    pad, color = parts["head_touch_crown"]
    shell, skin = parts["head"]
    # The entire footprint above the copper must be solid through to the crown.
    dz = p1b.np_to_vec(sol["R"][:, 2])
    face = max(pad.Faces, key=lambda f: f.CenterOfMass.dot(dz))
    cover = face.extrude(dz*1.7)
    return (color == "stator_copper" and skin == "pearl_white" and
            abs(face.CenterOfMass.z-(pose["base"]["hip_z"]+cfg.TORSO_Z_BASE+sol["t"][2]+98.3)) < .001
            and abs(cover.common(shell).Volume-cover.Volume) <= VOL_TOL and
            pad.distToShape(shell)[0] <= .01)


def check_tof_sightlines(parts: dict[str, tuple[Part.Shape, str]], hip_z: float) -> dict:
    """Trace center ray of each 35-deg downward, 18-deg outward VL53L5CX ToF to floor Z=0."""
    obstacles = [nm for nm in parts if any(k in nm for k in ("thigh_", "shank_", "wheel_", "knee_pitch_", "kickstand_", "parking_stand"))]
    specs = [
        ("FL", +1, +1,  94.5, +40.5, hip_z - 11.0),
        ("FR", +1, -1,  94.5, -40.5, hip_z - 11.0),
        ("RL", -1, +1, -94.5, +40.5, hip_z - 11.0),
        ("RR", -1, -1, -94.5, -40.5, hip_z - 11.0),
    ]
    reports = []
    for tag, sx, sy, px, py, pz in specs:
        yaw_deg = sy * 18.0 if sx > 0 else (180.0 - sy * 18.0)
        ray_shape = Part.makeLine(V(10.0, 0.0, 0.0), V(600.0, 0.0, 0.0))
        ray_shape.rotate(V(0, 0, 0), V(0, 1, 0), 35.0)
        ray_shape.rotate(V(0, 0, 0), V(0, 0, 1), yaw_deg)
        ray_shape.translate(V(px, py, pz))
        p0 = ray_shape.Vertexes[0].Point
        p1 = ray_shape.Vertexes[1].Point
        d = p1.sub(p0)
        t_floor = -p0.z / d.z if abs(d.z) > 1e-6 else -1.0
        hit = p0.add(d.multiply(t_floor))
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


def max_mesh_z(parts: dict[str, tuple[Part.Shape, str]]) -> float:
    return max(max(v.z for v in sh.tessellate(0.6)[0]) for sh, _ in parts.values())


def main() -> None:
    print("[Verify 1B-P1] 1/5 Running 15-DOF axial & ball-joint continuity check...", flush=True)
    pelvis_local, pelvis_meta = p1a.build_pelvis_parts()
    # Exercise the actual exported torso, including the recessed collar shelf.
    torso_doc = App.openDocument(str(cfg.TORSO_FCSTD))
    torso_local = {obj.Name: (obj.Shape.copy(), "") for obj in torso_doc.Objects}
    App.closeDocument(torso_doc.Name)
    poses_1b = sik.build_pass1b_poses()
    kin_tree = json.loads((cfg.ALICE_ROOT / "docs" / "KINEMATIC_TREE.json").read_text(encoding="utf-8"))

    comb_neut, neutral_sol = p1b.assemble_world_pose(pelvis_local, pelvis_meta, torso_local, poses_1b["standing_neutral"])
    crown_ok = check_crown(comb_neut, neutral_sol, poses_1b["standing_neutral"])
    print("  Crown covered:", crown_ok, flush=True)
    mates = check_all_mates(comb_neut, kin_tree)
    print(f"  Mates: {mates['total_checks']} checked, max={mates['max_distance_mm']} mm, failed={mates['failed_count']}", flush=True)
    for f in mates["failures"]:
        print("    MATE_FAIL:", f, flush=True)

    print(f"[Verify 1B-P1] 2/5 Running exact B-Rep interference & Stewart IK checks across 5 poses...", flush=True)
    pose_inter, pose_ik, pose_heights = {}, {}, {}
    neck = {}
    require(set(poses_1b) == {"standing_neutral", "excited_high_lift", "curious_head_tilt",
                               "slope_horizon_level", "fold_to_carry_pod"}, "Incomplete pose set")
    for pk, pcfg in poses_1b.items():
        if pk == "standing_neutral":
            comb, sol = comb_neut, neutral_sol
        else:
            comb, sol = p1b.assemble_world_pose(pelvis_local, pelvis_meta, torso_local, pcfg)
        neck[pk] = check_neck(comb, sol, pcfg)
        print(f"  {pk} capture: {len(neck[pk]['joints'])}/12", neck[pk]["failures"], flush=True)
        inter = check_interferences(comb, pk)
        pose_inter[pk] = inter
        z_top = round(max_mesh_z(comb), 2)
        pose_heights[pk] = z_top
        pose_ik[pk] = {
            "alphas_deg": sol["alphas_deg"],
            "rod_err_max_mm": sol["rod_err_max_mm"],
            "jacobian_rank": sol["jacobian_rank"],
            "jacobian_cond": sol["jacobian_cond"],
            "plate_center_torso_mm": [round(float(x), 2) for x in sol["t"]],
        }
        print(f"  {pk:22s} pairs={inter['pairs_broadphase_checked']:3d} max_vol={inter['max_common_volume_mm3']:.5f} "
              f"cols={inter['collision_count']} z_top={z_top} mm rank={sol['jacobian_rank']}", flush=True)
        for c in inter["collisions"]:
            print("    COL:", c, flush=True)

    print("[Verify 1B-P1] 3/5 Checking sightlines and height...", flush=True)
    # Check base Pass 1A cliff ToF rays + LiDAR FOV
    tof_report = check_tof_sightlines(comb_neut, poses_1b["standing_neutral"]["base"]["hip_z"])
    rib_shadow_deg = round(2.0 * 2.0 * math.degrees(math.atan((cfg.AERO_RIB_THICK / 2.0) / cfg.AERO_RIB_RADIUS)), 2)
    lidar_fov_deg = round(360.0 - rib_shadow_deg, 2)
    stand_h = pose_heights["standing_neutral"]
    fold_h = pose_heights["fold_to_carry_pod"]

    functional = {
        "standing_total_height_mm": stand_h,
        "standing_window_mm": [500.0, 550.0],
        "standing_ok": 500.0 <= stand_h <= 550.0,
        "folded_pod_total_height_mm": fold_h,
        "folded_max_mm": 340.0,
        "folded_ok": fold_h <= 340.0,
        "neutral_daylight_neck_gap_mm": sik.NEUTRAL_GAP_MM,
        "lidar_clear_fov_deg": lidar_fov_deg,
        "lidar_fov_ok": lidar_fov_deg >= 354.0,
        "tof_sightlines": tof_report,
        "tof_all_clear": tof_report["all_clear"],
        "stewart_rank6_all": all(v["jacobian_rank"] == 6 and v["rod_err_max_mm"] < 1e-6 for v in pose_ik.values()),
    }
    print(f"  ToF sightlines: all_clear={tof_report['all_clear']} | LiDAR FOV={lidar_fov_deg} deg | "
          f"stand={stand_h} mm | fold={fold_h} mm", flush=True)

    print("[Verify 1B-P1] 4/5 Checking 4 .FCStd files...", flush=True)
    fcstd_ok = {
        "pelvis_subasm": check_fcstd(cfg.PELVIS_FCSTD),
        "torso_subasm": check_fcstd(cfg.TORSO_FCSTD),
        "head_subasm": check_fcstd(p1b.HEAD_SUBASM_FCSTD),
        "combined_1b1": check_fcstd(p1b.COMBINED_1B_FCSTD),
    }
    for k, v in fcstd_ok.items():
        print(f"  {k}: {v['solid_count']} solids valid={v['all_valid']} bad={v['invalid_solids']}", flush=True)

    overall_pass = (
        all(v["all_valid"] for v in fcstd_ok.values())
        and mates["all_passed"] and crown_ok
        and all(v["passed"] for v in neck.values())
        and all(v["passed"] for v in pose_inter.values())
        and functional["standing_ok"]
        and functional["folded_ok"]
        and functional["lidar_fov_ok"]
        and functional["tof_all_clear"]
        and functional["stewart_rank6_all"]
    )
    report = {
        "project": "ALICE",
        "version": "1.1",
        "stage": "G1_Pass_1B_Part1_Body_And_Head_15DOF",
        "overall_pass": overall_pass,
        "freecad_version": App.Version()[:3],
        "tolerances": {"volume_mm3": VOL_TOL, "concentric_mm": .02, "seating_mm": .01},
        "fcstd_validity": fcstd_ok,
        "axial_mating_continuity": mates,
        "crown_covered": crown_ok,
        "mechanical_capture": neck,
        "stewart_ik_poses": pose_ik,
        "pose_heights_mm": pose_heights,
        "pose_interferences": pose_inter,
        "functional_checks": functional,
    }
    REPORT_1B.parent.mkdir(parents=True, exist_ok=True)
    REPORT_1B.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n[Verify 1B-P1] 5/5 Wrote {REPORT_1B}", flush=True)
    print(f"[Verify 1B-P1] OVERALL_PASS = {overall_pass}", flush=True)
    if not overall_pass:
        sys.exit(2)


if __name__ == "__main__":
    main()
