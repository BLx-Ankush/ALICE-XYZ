"""Deterministic FreeCAD CLI generator for Project ALICE v1.1 Pass 1A v2 (Sculpted Companion Body).

Builds:
  - cad/subassemblies/ALICE_Pelvis_And_Legs.FCStd  (7 DOF sculpted wheeled legs + tapered pelvis pod)
  - cad/subassemblies/ALICE_Torso_Core.FCStd       (Ø192 mm continuous egg torso + flush 360° LiDAR visor)
  - cad/ALICE_Pass1A_Assembly.FCStd                (combined standing-roam v2 assembly)
  - cad/exports/pass1a_v2_sculpted/                (STEP, STL previews, part_colors.json)

Design rules:
  - ZERO outer sharp rectangular bricks; smooth lofted BSpline/superellipsoid surfaces throughout.
  - Strict 3-tone companion palette: Satin Pearl White (#F2F4F7), Matte Charcoal (#23272E),
    Glossy Obsidian (#0F1319) + Soft Warm Amber (#FFB347) flush tummy LED inlay. Zero teal/red!
  - 2x slim 4 mm rear aero-ribs carry 4-wire CAN + Power across the waist (>= 354° clear LiDAR FOV).
  - Neck collar dish at Z ≈ 351 mm ready for Pass 1B (NO head, neck rods, or arms added here).
"""
from __future__ import annotations

import json
import math
import os
import sys
import zipfile
from pathlib import Path
from xml.sax.saxutils import escape

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import FreeCAD as App
import Part
from FreeCAD import Base

import pass1a_config as cfg

V = Base.Vector
M = Base.Matrix


# ---------------------------------------------------------------------------
# Transform & organic surface helpers
# ---------------------------------------------------------------------------
def rot_y(shape: Part.Shape, angle_deg: float, cx: float = 0.0, cy: float = 0.0, cz: float = 0.0) -> Part.Shape:
    s = shape.copy()
    s.rotate(V(cx, cy, cz), V(0, 1, 0), angle_deg)
    return s


def trans(shape: Part.Shape, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> Part.Shape:
    s = shape.copy()
    s.translate(V(dx, dy, dz))
    return s


def mirror_y(shape: Part.Shape) -> Part.Shape:
    """Mirror across XZ plane (Y -> -Y) keeping valid positive outward B-Rep orientation."""
    res = shape.mirror(V(0.0, 0.0, 0.0), V(0.0, 1.0, 0.0))
    if res.Volume < 0.0:
        res.reverse()
    return res


def box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> Part.Shape:
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl_y(cx: float, cz: float, y0: float, y1: float, radius: float) -> Part.Shape:
    return Part.makeCylinder(radius, y1 - y0, V(cx, y0, cz), V(0, 1, 0))


def cyl_z(cx: float, cy: float, z0: float, z1: float, radius: float) -> Part.Shape:
    return Part.makeCylinder(radius, z1 - z0, V(cx, cy, z0), V(0, 0, 1))


def cyl_x(cy: float, cz: float, x0: float, x1: float, radius: float) -> Part.Shape:
    return Part.makeCylinder(radius, x1 - x0, V(x0, cy, cz), V(1, 0, 0))


def superellipse_wire_xy(ax: float, by: float, z: float, n_pts: int = 72, power: float = 2.0,
                         x_off: float = 0.0) -> Part.Wire:
    """Closed high-res smooth superellipse wire (72 segs -> visually glassy-smooth, rock-solid OCCT booleans!)."""
    pts = []
    exp = 2.0 / power
    for i in range(n_pts):
        t = 2.0 * math.pi * i / n_pts
        ct, st = math.cos(t), math.sin(t)
        x = x_off + ax * math.copysign(abs(ct) ** exp, ct)
        y = by * math.copysign(abs(st) ** exp, st)
        pts.append(V(x, y, z))
    pts.append(pts[0])
    return Part.makePolygon(pts)


def loft_smooth(sections: list[tuple], power: float = 2.0,
                n_pts: int = 48, x_off: float = 0.0) -> Part.Shape:
    """Loft superellipse sections; accepts (ax, by, z) or (ax, by, z, sec_power) for smooth G1 morphing."""
    wires = []
    for sec in sections:
        ax, by, z = sec[0], sec[1], sec[2]
        pw = sec[3] if len(sec) >= 4 else power
        wires.append(superellipse_wire_xy(ax, by, z, n_pts=n_pts, power=pw, x_off=x_off))
    return Part.makeLoft(wires, True, False)


def rounded_rect_wire_xy(hx: float, hy: float, r: float, z: float) -> Part.Wire:
    r = min(r, hx - 0.1, hy - 0.1)
    pts = []
    segs = 8
    for cx, cy, start in ((hx - r, hy - r, 0), (-hx + r, hy - r, 90), (-hx + r, -hy + r, 180), (hx - r, -hy + r, 270)):
        for i in range(segs + 1):
            a = math.radians(start + 90.0 * i / segs)
            pts.append(V(cx + r * math.cos(a), cy + r * math.sin(a), z))
    pts.append(pts[0])
    return Part.makePolygon(pts)


def rounded_box(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, r: float) -> Part.Shape:
    w = rounded_rect_wire_xy((x1 - x0) / 2.0, (y1 - y0) / 2.0, r, z0)
    solid = Part.Face(w).extrude(V(0, 0, z1 - z0))
    solid.translate(V((x0 + x1) / 2.0, (y0 + y1) / 2.0, 0.0))
    return solid


def make_dome_cap_y(cx: float, cz: float, y_base: float, y_peak: float, radius: float) -> Part.Shape:
    """Smooth revolved domed circular joint cap along +Y (convex lens dome, sleek shadow line!)."""
    dy = y_peak - y_base
    if dy <= 0.1:
        return cyl_y(cx, cz, y_base, y_peak, radius)
    # Build smooth meridian profile in XY plane (X = local radial distance, Y = axial height) then revolve about Y
    pts = [V(radius, y_base, 0.0)]
    for i in range(1, 12):
        t = i / 12.0
        # Flattened superellipse dome for modern consumer-robotics silhouette
        ang = t * (math.pi / 2.0)
        rr = radius * (math.cos(ang) ** 0.72)
        yy = y_base + dy * (math.sin(ang) ** 0.90)
        pts.append(V(rr, yy, 0.0))
    pts.append(V(0.0, y_peak, 0.0))
    bs = Part.BSplineCurve()
    bs.interpolate(pts)
    e_curve = bs.toShape()
    e_bot = Part.makeLine(V(0.0, y_base, 0.0), V(radius, y_base, 0.0))
    e_axis = Part.makeLine(V(0.0, y_peak, 0.0), V(0.0, y_base, 0.0))
    face = Part.Face(Part.Wire([e_bot, e_curve, e_axis]))
    dome = face.revolve(V(0.0, 0.0, 0.0), V(0.0, 1.0, 0.0), 360.0)
    dome.translate(V(cx, 0.0, cz))
    return dome


def make_teardrop_fairing_z(y_center: float, half_t_top: float, half_t_bot: float,
                            z_top: float, z_bot: float,
                            rx_top: float, rx_mid: float, rx_bot: float,
                            x_shift_mid: float = 0.0, n_pts: int = 40) -> Part.Shape:
    """Lofted smooth teardrop-tapered organic limb fairing running vertically along Z."""
    def section_wire(cx: float, rx: float, hy: float, z: float) -> Part.Wire:
        pts = [V(cx + rx * math.cos(2.0 * math.pi * i / n_pts),
                 y_center + hy * math.sin(2.0 * math.pi * i / n_pts), z)
               for i in range(n_pts)]
        pts.append(pts[0])
        return Part.makePolygon(pts)

    span = z_top - z_bot
    specs = [
        (0.0,             rx_top,        half_t_top,                          z_top),
        (x_shift_mid*0.6, rx_top*1.08,   half_t_top*1.05,                     z_top - span*0.18),
        (x_shift_mid,     rx_mid,        0.5*(half_t_top + half_t_bot)*1.12,  z_top - span*0.42),
        (x_shift_mid*0.4, (rx_mid+rx_bot)*0.52, half_t_bot*1.05,              z_top - span*0.74),
        (0.0,             rx_bot,        half_t_bot,                          z_bot),
    ]
    return Part.makeLoft([section_wire(*sp) for sp in specs], True, False)


def make_arc_sector_y(cx: float, cz: float, y0: float, y1: float,
                      r_in: float, r_out: float, a0_deg: float, a1_deg: float,
                      steps: int = 28) -> Part.Shape:
    outer_pts, inner_pts = [], []
    for i in range(steps + 1):
        a = math.radians(a0_deg + (a1_deg - a0_deg) * i / steps)
        outer_pts.append(V(cx + r_out * math.sin(a), y0, cz + r_out * math.cos(a)))
        inner_pts.append(V(cx + r_in * math.sin(a), y0, cz + r_in * math.cos(a)))
    poly = outer_pts + list(reversed(inner_pts)) + [outer_pts[0]]
    return Part.Face(Part.makePolygon(poly)).extrude(V(0, y1 - y0, 0))


def safe_fuse(shapes: list[Part.Shape]) -> Part.Shape:
    res = shapes[0].copy()
    for s in shapes[1:]:
        cand = res.fuse(s)
        res = cand
    refined = res.removeSplitter()
    return refined if (refined.isValid() and refined.Volume > 0.0) else res


def ensure_valid(name: str, shape: Part.Shape) -> Part.Shape:
    if not shape.isValid() or shape.Volume <= 0.0:
        raise RuntimeError(f"Invalid solid '{name}': valid={shape.isValid()}, vol={shape.Volume}")
    return shape


# ---------------------------------------------------------------------------
# Color injection into FreeCAD .FCStd archives
# ---------------------------------------------------------------------------
def pack_rgba_uint32(rgba: tuple[float, float, float, float]) -> int:
    r = max(0, min(255, int(round(rgba[0] * 255))))
    g = max(0, min(255, int(round(rgba[1] * 255))))
    b = max(0, min(255, int(round(rgba[2] * 255))))
    return (r << 24) | (g << 16) | (b << 8)


def assembly_camera(bounds: Base.BoundBox) -> str:
    """Coin stores a camera position and an axis-angle rotation in radians."""
    rotation = App.Rotation(V(0, 0, 1), 56).multiply(App.Rotation(V(1, 0, 0), 76))
    height = 1.02 * bounds.DiagonalLength
    distance = 2 * height
    position = bounds.Center + rotation.multVec(V(0, 0, distance))
    axis = rotation.Axis
    return (
        "OrthographicCamera { viewportMapping ADJUST_CAMERA "
        f"position {position.x} {position.y} {position.z} "
        f"orientation {axis.x} {axis.y} {axis.z} {rotation.Angle} "
        f"nearDistance {distance-height} farDistance {distance+height} "
        f"focalDistance {distance} height {height} }}"
    )


def inject_gui_colors(fcstd_path: Path, color_map: dict[str, tuple[float, float, float, float]],
                      bounds: Base.BoundBox) -> None:
    items = []
    for name, rgba in color_map.items():
        val = pack_rgba_uint32(rgba)
        transp = max(0, min(95, int(round((1.0 - rgba[3]) * 100))))
        items.append(
            f'    <ViewProvider name="{escape(name)}" expanded="0">\n'
            f'      <Properties Count="4">\n'
            f'        <Property name="DisplayMode" type="App::PropertyEnumeration">\n'
            f'          <Integer value="1"/>\n'
            f'        </Property>\n'
            f'        <Property name="ShapeColor" type="App::PropertyColor">\n'
            f'          <PropertyColor value="{val}"/>\n'
            f'        </Property>\n'
            f'        <Property name="Transparency" type="App::PropertyPercent">\n'
            f'          <PropertyPercent value="{transp}"/>\n'
            f'        </Property>\n'
            f'        <Property name="Visibility" type="App::PropertyBool">\n'
            f'          <PropertyBool value="true"/>\n'
            f'        </Property>\n'
            f'      </Properties>\n'
            f'    </ViewProvider>'
        )
    gui_xml = (
        "<?xml version='1.0' encoding='utf-8'?>\n"
        '<Document SchemaVersion="1">\n'
        f'  <ViewProviderData Count="{len(items)}">\n'
        + "\n".join(items)
        + "\n  </ViewProviderData>\n"
        f'  <Camera settings="{assembly_camera(bounds)}"/>\n'
        "</Document>\n"
    )
    tmp_zip = fcstd_path.with_suffix(".fcstd.tmp")
    with zipfile.ZipFile(fcstd_path, "r") as zin, zipfile.ZipFile(tmp_zip, "w", zipfile.ZIP_DEFLATED) as zout:
        for info in zin.infolist():
            if info.filename != "GuiDocument.xml":
                zout.writestr(info, zin.read(info.filename))
        zout.writestr("GuiDocument.xml", gui_xml.encode("utf-8"))
    os.replace(tmp_zip, fcstd_path)


# ---------------------------------------------------------------------------
# Reusable COTS part builders
# ---------------------------------------------------------------------------
def build_sts3215_servo(y0: float, y1: float, body_axis: str = "z_up") -> Part.Shape:
    near = cfg.SERVO_SPLINE_OFFSET
    far = cfg.SERVO_L - near
    hw = cfg.SERVO_W / 2.0
    if body_axis == "z_up":
        case = rounded_box(-hw, hw, y0, y1, -near, far, 2.5)
        ear_l = box(-hw - 4.0, -hw + 0.5, y0 + 2.0, y1 - 2.0, far - 10.5, far - 6.5)
        ear_r = box(hw - 0.5, hw + 4.0, y0 + 2.0, y1 - 2.0, far - 10.5, far - 6.5)
        spline_boss = cyl_y(0.0, 0.0, y1 - 0.5, y1 + 0.15, 6.2)
        idle_boss = cyl_y(0.0, 0.0, y0 - 0.15, y0 + 0.5, 5.0)
        return safe_fuse([case, ear_l, ear_r, spline_boss, idle_boss])
    elif body_axis == "x_neg":
        case = rounded_box(-far, near, y0, y1, -hw, hw, 2.5)
        ear_top = box(-far + 6.5, -far + 10.5, y0 + 2.0, y1 - 2.0, hw - 0.5, hw + 3.5)
        ear_bot = box(-far + 6.5, -far + 10.5, y0 + 2.0, y1 - 2.0, -hw - 3.5, -hw + 0.5)
        spline_boss = cyl_y(0.0, 0.0, y1 - 0.5, y1 + 0.15, 6.2)
        idle_boss = cyl_y(0.0, 0.0, y0 - 0.15, y0 + 0.5, 5.0)
        return safe_fuse([case, ear_top, ear_bot, spline_boss, idle_boss])
    raise ValueError(body_axis)


def build_servo_horn(y0: float, y1: float) -> Part.Shape:
    disk = cyl_y(0.0, 0.0, y0, y1, cfg.HORN_OD / 2.0)
    return disk.cut(cyl_y(0.0, 0.0, y0 - 1.0, y1 + 1.0, cfg.PIN_OD / 2.0 + cfg.PIN_FIT_CLEAR))


def build_linkage_pin(y_inner: float, y_outer: float, head_on_outer: bool = True, head_h: float = 1.4) -> Part.Shape:
    shaft = cyl_y(0.0, 0.0, y_inner, y_outer + (0.2 if head_on_outer else -0.2), cfg.PIN_OD / 2.0)
    if head_on_outer:
        head = cyl_y(0.0, 0.0, y_outer + 0.10, y_outer + 0.10 + head_h, 4.0)
    else:
        head = cyl_y(0.0, 0.0, y_inner - 0.10 - head_h, y_inner - 0.10, 4.0)
    return safe_fuse([shaft, head])


def build_passive_bearing_pin(y_servo_face: float, y_ear_outer: float) -> Part.Shape:
    y_lo, y_hi = min(y_servo_face, y_ear_outer), max(y_servo_face, y_ear_outer)
    pin = cyl_y(0.0, 0.0, y_lo - (0.2 if y_ear_outer < y_servo_face else 0.0),
                y_hi + (0.2 if y_ear_outer >= y_servo_face else 0.0), 2.0)
    collar = (cyl_y(0.0, 0.0, y_lo - 1.5, y_lo - 0.10, 5.0)
              if y_ear_outer < y_servo_face else
              cyl_y(0.0, 0.0, y_hi + 0.10, y_hi + 1.5, 5.0))
    return safe_fuse([pin, collar])


# ---------------------------------------------------------------------------
# Subassembly 1: Tapered Matte-Charcoal Pelvis Pod + 7-DOF Sculpted Legs
# ---------------------------------------------------------------------------
def build_pelvis_parts(precision=False) -> tuple[dict[str, tuple[Part.Shape, str]], dict[str, str]]:
    parts: dict[str, tuple[Part.Shape, str]] = {}
    z_bot = cfg.PELVIS_Z_BOT      # -36.0
    bx0, bx1 = cfg.BATT_BAY_X_MIN, cfg.BATT_BAY_X_MAX   # -86.0 .. +58.0
    by = cfg.BATT_BAY_W / 2.0                           # 38.0

    # Keep pillowy stadium fullness up past Board 1 corners (power 3.4 -> 2.0) so ZERO internal PCB peeks!
    pelvis_sec_p = [
        (ax, by, z, 3.4 - 1.4 * max(0.0, (z - 10.0) / 26.0))
        for ax, by, z in cfg.PELVIS_LOWER_SECTIONS
    ]
    pelvis_hull = loft_smooth(pelvis_sec_p, power=3.4, n_pts=56)

    # Lower chamfer pocket for dog-leg kickstand sweep (inside front nose belly, invisible from above!)
    nose_sweep_cut = Part.Face(Part.makePolygon([
        V(96.0, -32.0, z_bot - 2.0),
        V(122.0, -32.0, z_bot - 2.0),
        V(122.0, -32.0, -21.0),
        V(96.0, -32.0, z_bot - 2.0),
    ])).extrude(V(0, 64.0, 0))

    # Internal cavities: battery bay (144x76x40 mm), Board 1 deck (strictly inside Pelvis skin!), kickstand pocket
    batt_cut = box(bx0, bx1, -by, by, z_bot - 2.0, -32.5 + cfg.BATT_BAY_H)
    elec_cut = box(-69.5, 56.0, -32.5, 32.5, 10.5, 29.0)
    kick_cut = box(cfg.KICK_SERVO_X0 - 1.0, cfg.KICK_SERVO_X1 + 1.0,
                   -cfg.KICK_SERVO_Y_HALF - 0.5, cfg.KICK_SERVO_Y_HALF + 0.5,
                   z_bot - 2.0, cfg.KICK_SERVO_Z1 + 4.0)
    kick_horn_slot_l = box(cfg.KICK_SERVO_X0 - 1.0, 120.0,
                           cfg.KICK_SERVO_Y_HALF - 0.5, cfg.KICK_ARM_Y1 + 3.0,
                           z_bot - 2.0, cfg.KICK_PIVOT_Z + 12.0)
    kick_horn_slot_r = mirror_y(kick_horn_slot_l)

    pelvis_body = pelvis_hull.cut(nose_sweep_cut).cut(batt_cut).cut(elec_cut).cut(kick_cut).cut(kick_horn_slot_l).cut(kick_horn_slot_r)

    # Top curved waist cup (Z_p = 33.92..36.0): smoothly bridges a_X=92.0, b_Y=56 -> 74 (NO flat shelf!)
    waist_cup = loft_smooth([
        (93.0, 56.0, 34.0, 2.0),
        (92.0, 74.0, 36.0, 2.0),
    ], power=2.0, n_pts=56)
    for sx in (-1, 1):
        for sy in (-1, 1):
            waist_cup = waist_cup.cut(cyl_z(sx * 48.0, sy * 48.0, 33.0, 38.0, 1.7))

    # Enclosed Hip Servo Cowling Pods (build L and R directly without BSpline mirror!)
    def make_hip_saddle(sign: float) -> Part.Shape:
        y0_pod = 46.0 if sign > 0 else -(cfg.HIP_SERVO_Y1 + 0.4)
        y1_pod = (cfg.HIP_SERVO_Y1 + 0.4) if sign > 0 else -46.0
        sy0 = cfg.HIP_SERVO_Y0 if sign > 0 else -cfg.HIP_SERVO_Y1
        sy1 = cfg.HIP_SERVO_Y1 if sign > 0 else -cfg.HIP_SERVO_Y0
        ey_lo = 46.0 if sign > 0 else -(cfg.THIGH_INNER_EAR_Y0 - 1.2)
        ey_hi = (cfg.THIGH_INNER_EAR_Y0 - 1.2) if sign > 0 else -46.0
        top_cap = rounded_box(-16.5, 16.5, y0_pod, y1_pod, 27.6, 35.8, 7.5)
        rear_ch = rounded_box(-17.0, -12.42, sy0 - 0.3 if sign > 0 else sy0, sy1 if sign > 0 else sy1 + 0.3, 27.6, 35.2, 2.0)
        front_ch = rounded_box(12.42, 17.0, sy0 - 0.3 if sign > 0 else sy0, sy1 if sign > 0 else sy1 + 0.3, 27.6, 35.2, 2.0)
        gusset = box(-16.5, 16.5, ey_lo, ey_hi, 16.0, 32.5)
        # Sculpted pill dome housing wrapping upper servo (built natively on each side, zero BSpline mirror!)
        cowl = loft_smooth([
            (21.0, 22.0, 27.6),
            (21.5, 22.5, 31.5),
            (19.5, 20.5, 35.8),
        ], power=2.4, n_pts=32)
        cowl.translate(V(0.0, sign * 0.5 * (cfg.HIP_SERVO_Y0 + cfg.HIP_SERVO_Y1 + 0.4), 0.0))
        sad = safe_fuse([top_cap, rear_ch, front_ch, gusset, cowl])
        # Exact servo pocket cutout
        sad = sad.cut(box(-12.42, 12.42, y0_pod - 0.6, y1_pod + 0.6, -12.0, 33.88))
        sad = sad.cut(box(-16.8, 16.8, y0_pod - 0.6, y1_pod + 0.6, -13.0, 27.55))
        return sad

    hip_pod_outer_y = cfg.HIP_SERVO_Y1 + 0.4
    hip_saddle_l = make_hip_saddle(+1.0)
    hip_saddle_r = make_hip_saddle(-1.0)

    # 4x Flush Contoured Cliff/Pit ToF Bezels (35 deg downward & 15 deg outward, blended smoothly into nose/tail curves!)
    tof_housing_list = []
    tof_solids: dict[str, Part.Shape] = {}
    tof_specs = [
        ("FL", +1, +1,  94.5, +40.5, -11.0),
        ("FR", +1, -1,  94.5, -40.5, -11.0),
        ("RL", -1, +1, -94.5, +40.5, -11.0),
        ("RR", -1, -1, -94.5, -40.5, -11.0),
    ]
    # Build bezel from clean revolved/rounded cylinder-cone instead of rotated periodic BSpline loft!
    for tag, sx, sy, px, py, pz in tof_specs:
        if precision and sx < 0:
            px,py,pz=-104.,sy*27.,-14.
        bezel = Part.makeCylinder(8.2, 14.0, V(-7.0, 0.0, 0.0), V(1.0, 0.0, 0.0))
        bezel_cham = Part.makeCone(8.2, 6.8, 2.0, V(5.0, 0.0, 0.0), V(1.0, 0.0, 0.0))
        bezel = safe_fuse([Part.makeCylinder(8.2, 12.0, V(-7.0, 0.0, 0.0), V(1.0, 0.0, 0.0)), bezel_cham])
        pocket = cyl_x(0.0, 0.0, 1.5, 11.0, 5.2)
        bezel = bezel.cut(pocket)
        tof_mod = cyl_x(0.0, 0.0, 1.65, 6.2, 4.9)

        yaw_deg = sy * 18.0 if sx > 0 else (180.0 - sy * 18.0)
        if precision and sx < 0:
            yaw_deg=180.+sy*32.
        for sh_list, sh in ((tof_housing_list, bezel), (None, tof_mod)):
            s = sh.copy()
            s.rotate(V(0, 0, 0), V(0, 1, 0), 35.0)
            s.rotate(V(0, 0, 0), V(0, 0, 1), yaw_deg)
            s.translate(V(px, py, pz))
            if sh_list is not None:
                sh_list.append(s)
            else:
                tof_solids[f"cliff_tof_{tag}"] = ensure_valid(f"cliff_tof_{tag}", s)

    # Flush Rear Weather-Sealed Charge Port Recess (contoured dark oval — ZERO protruding red block!)
    charge_cut = cyl_x(18.0, 16.0, -120.0, -96.0, 7.5)
    pelvis_solid = safe_fuse([pelvis_body, waist_cup, hip_saddle_l, hip_saddle_r, *tof_housing_list])
    pelvis_solid = pelvis_solid.cut(batt_cut).cut(elec_cut).cut(charge_cut)
    pelvis_solid = pelvis_solid.cut(box(-16.8, 16.8, cfg.HIP_SERVO_Y0 - 0.1, hip_pod_outer_y + 1.0, 20.0, 27.55))
    pelvis_solid = pelvis_solid.cut(box(-16.8, 16.8, -hip_pod_outer_y - 1.0, -cfg.HIP_SERVO_Y0 + 0.1, 20.0, 27.55))
    pelvis_solid = pelvis_solid.cut(box(-12.42, 12.42, cfg.HIP_SERVO_Y0 - 0.1, hip_pod_outer_y + 1.0, 20.0, 33.88))
    pelvis_solid = pelvis_solid.cut(box(-12.42, 12.42, -hip_pod_outer_y - 1.0, -cfg.HIP_SERVO_Y0 + 0.1, 20.0, 33.88))
    for sh_tof in tof_solids.values():
        pelvis_solid = pelvis_solid.cut(sh_tof)
    if precision:
        for tag in ['RL','RR']:
            sensor=tof_solids['cliff_tof_'+tag]
            direction=next(f.Surface.Axis for f in sensor.Faces if isinstance(f.Surface,Part.Cylinder))
            pelvis_solid=pelvis_solid.cut(Part.makeCylinder(5.2,18,sensor.CenterOfGravity-2.42*direction,direction))

    # Flush contoured matte-charcoal charge port cover (0.20 mm seam gap, flush with rounded rear nose curve!)
    cport = cyl_x(18.0, 16.0, -110.0, -96.15, 7.25).common(pelvis_hull)
    parts["pelvis"] = (ensure_valid("pelvis", pelvis_solid), "charcoal")
    parts["pelvis_charge_port"] = (ensure_valid("pelvis_charge_port", cport), "charcoal_soft")

    # Board 1 M3 brass standoffs (shifted +12 mm forward to X=-24.0 so ZERO rear-wall corner peek!)
    pcb1_cx, pcb1_cy = -24.0, 0.0
    so_list = [cyl_z(pcb1_cx + sx * 38.5, pcb1_cy + sy * 26.0, 10.55, 10.55 + cfg.STANDOFF_H, cfg.STANDOFF_OD / 2.0)
               for sx in (-1, 1) for sy in (-1, 1)]
    parts["pelvis_pcb1_standoffs"] = (ensure_valid("pelvis_pcb1_standoffs", safe_fuse(so_list)), "pin_brass")

    # Latched bottom battery door (flush matte-charcoal closing Z = -36.0..-32.55)
    door = rounded_box(bx0 + 0.3, bx1 - 0.3, -by + 0.3, by - 0.3, z_bot, -32.55, 2.5)
    latch_rear = rounded_box(bx0 + 0.5, bx0 + 10.0, -12.0, 12.0, z_bot - 1.0, z_bot + 0.2, 2.0)
    parts["pelvis_battery_door"] = (ensure_valid("pelvis_battery_door", safe_fuse([door, latch_rear])), "charcoal_soft")

    # 4S1P LiFePO4 battery pack (exact 142 x 74 x 38 mm envelope)
    batt = rounded_box(bx0 + 1.0, bx0 + 1.0 + cfg.BATT_L,
                       -cfg.BATT_W / 2.0, cfg.BATT_W / 2.0,
                       -31.5, -31.5 + cfg.BATT_H, 2.5)
    parts["battery_4s1p_lifepo4"] = (ensure_valid("battery_4s1p_lifepo4", batt), "battery_pack")

    # Board 1 (ALICE_Pelvis_Power_Locomotion, exact 85.0 x 60.0 x 1.6 mm)
    pcb1_z0 = 10.55 + cfg.STANDOFF_H + cfg.BOLT_MATE_GAP
    pcb1 = box(pcb1_cx - cfg.PCB1_L / 2.0, pcb1_cx + cfg.PCB1_L / 2.0,
               pcb1_cy - cfg.PCB1_W / 2.0, pcb1_cy + cfg.PCB1_W / 2.0,
               pcb1_z0, pcb1_z0 + cfg.PCB1_T)
    esp1 = box(pcb1_cx - 34.0, pcb1_cx - 16.0, -10.0, 10.0, pcb1_z0 + 1.6, pcb1_z0 + 5.0)
    parts["pelvis_pcb_board1"] = (ensure_valid("pelvis_pcb_board1", safe_fuse([pcb1, esp1])), "pcb_dark")

    # 4x Cliff ToF obsidian optical windows
    for k, sh in tof_solids.items():
        parts[k] = (sh, "obsidian_solid")

    # -----------------------------------------------------------------------
    # 2. Tucked 0-Watt Belly Kickstand (smooth Matte Charcoal aero arms!)
    # -----------------------------------------------------------------------
    k_servo = trans(build_sts3215_servo(-cfg.KICK_SERVO_Y_HALF, cfg.KICK_SERVO_Y_HALF, body_axis="x_neg"),
                    cfg.KICK_PIVOT_X, 0.0, cfg.KICK_PIVOT_Z)
    parts["drive_kickstand_pitch"] = (ensure_valid("drive_kickstand_pitch", k_servo), "charcoal")

    ky0, ky1 = cfg.KICK_SERVO_Y_HALF + cfg.RUN_CLEAR, cfg.KICK_SERVO_Y_HALF + cfg.RUN_CLEAR + cfg.HORN_T
    parts["kickstand_pitch_horn"] = (ensure_valid("kickstand_pitch_horn", build_servo_horn(ky0, ky1)), "horn_alum")
    parts["kickstand_pitch_linkage_pin"] = (
        ensure_valid("kickstand_pitch_linkage_pin", build_linkage_pin(ky0 + cfg.PIN_FIT_CLEAR, cfg.KICK_ARM_Y1, True)),
        "pin_brass",
    )
    parts["kickstand_inner_pivot_pin"] = (
        ensure_valid("kickstand_inner_pivot_pin", build_passive_bearing_pin(-cfg.KICK_SERVO_Y_HALF - cfg.RUN_CLEAR, -cfg.KICK_ARM_Y1)),
        "bearing_steel",
    )

    leg_end_z = -(cfg.KICK_LEG_LEN - cfg.KICK_PAD_EXTRA - 3.5)
    dx = cfg.KICK_DOGLEG_X
    ah = cfg.KICK_ARM_H / 2.0
    arm_solids = []
    for side_y0, side_y1 in ((cfg.KICK_ARM_Y0, cfg.KICK_ARM_Y1), (-cfg.KICK_ARM_Y1, -cfg.KICK_ARM_Y0)):
        hub = cyl_y(0.0, 0.0, side_y0, side_y1, 7.5)
        dog = rounded_box(0.0, dx + ah, side_y0, side_y1, -ah, ah, 1.8)
        leg = rounded_box(dx - ah, dx + ah, side_y0, side_y1, leg_end_z, ah, 1.8)
        arm_solids.extend([hub, dog, leg])
    crossbar = rounded_box(dx - ah, dx + ah, -cfg.KICK_FOOT_HALF_Y, cfg.KICK_FOOT_HALF_Y,
                           leg_end_z - 3.5, leg_end_z + 3.5, 2.2)
    arm_solids.append(crossbar)
    kick_fork = safe_fuse(arm_solids).cut(cyl_y(0.0, 0.0, -cfg.KICK_ARM_Y1 - 1.0, cfg.KICK_ARM_Y1 + 1.0,
                                                cfg.PIN_OD / 2.0 + cfg.PIN_FIT_CLEAR))
    parts["kickstand_pitch_kickstand"] = (ensure_valid("kickstand_pitch_kickstand", kick_fork), "charcoal_soft")

    pad_top = leg_end_z - 3.55
    pad_bot = -cfg.KICK_LEG_LEN
    pad_l = rounded_box(dx - 3.5, dx + 5.5, 20.0, cfg.KICK_FOOT_HALF_Y, pad_bot, pad_top, 2.4)
    pad_r = rounded_box(dx - 3.5, dx + 5.5, -cfg.KICK_FOOT_HALF_Y, -20.0, pad_bot, pad_top, 2.4)
    pad_bridge = rounded_box(dx - 2.5, dx + 3.5, -21.0, 21.0, pad_bot + 1.0, pad_top, 1.5)
    parts["parking_stand"] = (ensure_valid("parking_stand", safe_fuse([pad_l, pad_r, pad_bridge])), "charcoal")

    # -----------------------------------------------------------------------
    # 3. Sculpted Teardrop Wheeled Legs & Satin-White Domed Motor Pods (L mirrored to R)
    # -----------------------------------------------------------------------
    hip_servo_l = build_sts3215_servo(cfg.HIP_SERVO_Y0, cfg.HIP_SERVO_Y1, body_axis="z_up")
    hip_horn_l = build_servo_horn(cfg.HIP_HORN_Y0, cfg.HIP_HORN_Y1)
    hip_pin_l = build_linkage_pin(cfg.HIP_HORN_Y0 + cfg.PIN_FIT_CLEAR, cfg.THIGH_OUTER_EAR_Y1, True)
    hip_inner_pin_l = build_passive_bearing_pin(cfg.HIP_SERVO_Y0 - cfg.RUN_CLEAR, cfg.THIGH_INNER_EAR_Y0)

    # Thigh (Femur, 115.0 mm) — Satin Pearl White teardrop fairing + circular domed Ø56 mm outer hip cap!
    t_out_ear = cyl_y(0.0, 0.0, cfg.THIGH_OUTER_EAR_Y0, cfg.THIGH_OUTER_EAR_Y1, 16.0)
    t_in_ear = cyl_y(0.0, 0.0, cfg.THIGH_INNER_EAR_Y0, cfg.THIGH_INNER_EAR_Y1, 13.0)
    t_bridge = make_arc_sector_y(0.0, 0.0, cfg.THIGH_INNER_EAR_Y0, cfg.THIGH_OUTER_EAR_Y1, 17.6, 21.6, 115.0, 165.0, steps=18)
    t_tab_l = rot_y(box(-6.0, 6.0, cfg.THIGH_OUTER_EAR_Y0, cfg.THIGH_OUTER_EAR_Y1, 10.0, 21.6), 140.0)
    t_tab_i = rot_y(box(-6.0, 6.0, cfg.THIGH_INNER_EAR_Y0, cfg.THIGH_INNER_EAR_Y1, 10.0, 21.6), 140.0)

    # Smooth domed circular hip end-cap (Ø50 mm, capped at Y=103.5 -> 0.4 mm clear of folded shank_L!)
    hip_dome = make_dome_cap_y(0.0, 0.0, cfg.THIGH_OUTER_EAR_Y1 - 0.5, cfg.THIGH_OUTER_EAR_Y1 + 5.1, 25.0)
    hip_dome = hip_dome.cut(cyl_y(0.0, 0.0, cfg.THIGH_OUTER_EAR_Y0 - 1.0, cfg.THIGH_OUTER_EAR_Y1 + 2.0, 5.2))
    # Sculpted teardrop outer Femur fairing (100% smooth lofted compound curves, NO flat rectangular bar!)
    femur_y_mid = cfg.THIGH_OUTER_EAR_Y0 + 3.2   # centered at ~97.6 mm
    femur_fairing = make_teardrop_fairing_z(
        y_center=femur_y_mid, half_t_top=3.2, half_t_bot=3.0,
        z_top=-6.0, z_bot=-80.0,
        rx_top=17.5, rx_mid=19.5, rx_bot=15.0, x_shift_mid=-2.0,
    )
    # Trim inner & outer faces strictly within [THIGH_OUTER_EAR_Y0, THIGH_OUTER_EAR_Y1 + 5.0] -> clear of folded shank!
    femur_fairing = femur_fairing.common(box(-30.0, 30.0, cfg.THIGH_OUTER_EAR_Y0, cfg.THIGH_OUTER_EAR_Y1 + 3.0, -82.0, 0.0))

    # Enclosed Knee Servo Pod on Thigh (smooth rounded Matte Charcoal inner/rear cowling wrapping STS3215-12V!)
    # Lower cylindrical drum R=16.95 mm fits 0.65 mm inside shank U-bridge (r_in=17.6) at ALL angles incl. 176.5° fold!
    knee_z = -cfg.L_FEMUR
    knee_top_z = knee_z + cfg.SERVO_L - cfg.SERVO_SPLINE_OFFSET  # -81.15
    ear_top_z = knee_top_z - 6.0
    knee_y0, knee_y1 = cfg.KNEE_SERVO_Y0, cfg.KNEE_SERVO_Y1
    # Lower circular drum encloses bottom/rear/inner servo face without interfering with rotating U-bridge!
    knee_drum_lower = cyl_y(0.0, knee_z, knee_y0 + 0.05, knee_y1 - 0.05, 17.15)
    # Upper rounded capsule encloses upper servo walls & ears above U-bridge sweep!
    knee_pod_shell = loft_smooth([
        (16.8, 18.8, knee_top_z - 16.5, 2.6),
        (17.5, 20.0, knee_top_z - 8.5, 2.6),
        (17.5, 20.0, knee_top_z - 0.5, 2.4),
        (16.8, 19.6, knee_top_z + 5.2, 2.4),
    ], power=2.4, n_pts=36)
    knee_pod_shell.translate(V(0.0, 0.5 * (knee_y0 + knee_y1), 0.0))
    # Rear rounded spine blending drum into upper capsule cleanly
    knee_upper_wrap = rounded_box(-17.4, 15.0, knee_y0 - 0.1, knee_y1 + 0.1, knee_z + 17.8, knee_top_z + 5.0, 5.5)
    knee_saddle = safe_fuse([
        knee_drum_lower,
        knee_pod_shell,
        knee_upper_wrap,
        rounded_box(-18.6, 15.0, knee_y0 - 0.5, cfg.THIGH_OUTER_EAR_Y0 + 6.0, knee_top_z + 0.05, knee_top_z + 5.0, 3.0),
    ])
    # Exact hollow servo cavity + inner passive bearing bore + lower bridge slot relief
    knee_saddle = knee_saddle.cut(box(-12.42, 12.42, knee_y0 - 0.5, knee_y1 + 0.5, knee_z - 11.45, knee_top_z + 0.05))
    knee_saddle = knee_saddle.cut(box(-16.55, 16.55, knee_y0 + 1.5, knee_y1 - 1.5, knee_top_z - 10.65, knee_top_z - 6.35))
    knee_saddle = knee_saddle.cut(cyl_y(0.0, knee_z, knee_y0 - 1.0, knee_y1 + 1.0, 5.3))
    # Clip inner face of lower drum outside shank inner ear (Y>=64.55) and outside U-bridge inner radius 17.2!
    # Also ensure upper shroud clears folded shank U-bridge (r<=17.2 for Z<=knee_z+17.5!)
    bridge_clear_ring = cyl_y(0.0, knee_z, knee_y0 - 2.0, knee_y1 + 2.0, 22.0).cut(
        cyl_y(0.0, knee_z, knee_y0 - 3.0, knee_y1 + 3.0, 17.2)
    )
    knee_saddle = knee_saddle.cut(bridge_clear_ring.common(box(-30.0, 30.0, knee_y0 - 2.0, knee_y1 + 2.0, knee_z - 25.0, knee_z + 17.5)))
    # Carve neat vertical slot for shank outer face clearance & lower rear cap!
    knee_cowl_part = knee_saddle.common(box(-22.0, 22.0, knee_y0 - 0.1, knee_y1 + 0.1, knee_z - 18.0, knee_top_z + 0.04))
    knee_saddle_white = knee_saddle.cut(box(-24.0, 24.0, knee_y0 - 2.0, knee_y1 + 2.0, knee_z - 22.0, knee_top_z + 0.04))

    thigh_l = safe_fuse([t_out_ear, t_in_ear, t_bridge, t_tab_l, t_tab_i, hip_dome, femur_fairing, knee_saddle_white])
    thigh_l = thigh_l.cut(cyl_y(0.0, 0.0, cfg.THIGH_INNER_EAR_Y0 - 1.0, cfg.THIGH_OUTER_EAR_Y1 + 1.0,
                                cfg.PIN_OD / 2.0 + cfg.PIN_FIT_CLEAR))

    # Satin Pearl White Domed Knee Cowling End-Cap (knee_pitch_L_shield: Ø50 mm convex cap over outer knee gear!)
    ks_y_in = cfg.SHANK_OUTER_EAR_Y1 + 2.4    # 106.8 mm (clear of pin head 105.9 & shank beam <=105.9!)
    ks_y_out = ks_y_in + 4.2                  # 111.0 mm (1.0 mm clear inside tire Y0=112.0!)
    ks_dome = make_dome_cap_y(0.0, knee_z, ks_y_in, ks_y_out, 25.0)
    # Protective upper curved dust shroud wrapping strictly outside shank_L (Y>=106.8) & servo!
    ks_hood = make_arc_sector_y(0.0, knee_z, ks_y_in, ks_y_in + 2.6, 23.8, 26.8, -50.0, 50.0, steps=20)
    ks_spine = rounded_box(-7.5, 7.5, ks_y_in, ks_y_in + 2.6, knee_z + 18.0, knee_top_z + 7.5, 2.5)
    # Outer top mounting tab on far-rear saddle shoulder (X in [-18.5, -16.8]) clears shank in ALL 4 poses!
    ks_mount = box(-18.5, -16.8, cfg.THIGH_OUTER_EAR_Y0 + 5.65, ks_y_in + 2.6, knee_top_z + 5.05, knee_top_z + 7.5)
    ks_bridge = box(-18.5, 7.0, ks_y_in, ks_y_in + 2.6, knee_top_z + 5.05, knee_top_z + 7.5)
    knee_shield_l = safe_fuse([ks_dome, ks_hood, ks_spine, ks_mount, ks_bridge])

    knee_servo_l = trans(build_sts3215_servo(cfg.KNEE_SERVO_Y0, cfg.KNEE_SERVO_Y1, body_axis="z_up"), 0.0, 0.0, knee_z)
    knee_horn_l = build_servo_horn(cfg.KNEE_HORN_Y0, cfg.KNEE_HORN_Y1)
    knee_pin_l = build_linkage_pin(cfg.KNEE_HORN_Y0 + cfg.PIN_FIT_CLEAR, cfg.SHANK_OUTER_EAR_Y1, True)
    knee_inner_pin_l = build_passive_bearing_pin(cfg.KNEE_SERVO_Y0 - cfg.RUN_CLEAR, cfg.SHANK_INNER_EAR_Y0)

    # Shank (Tibia, 115.0 mm) — Satin Pearl White lofted teardrop fairing + Matte Charcoal inner clevis!
    s_out_ear = cyl_y(0.0, 0.0, cfg.SHANK_OUTER_EAR_Y0, cfg.SHANK_OUTER_EAR_Y1, 13.5)
    s_in_ear = cyl_y(0.0, 0.0, cfg.SHANK_INNER_EAR_Y0, cfg.SHANK_INNER_EAR_Y1, 13.0)
    s_bridge = make_arc_sector_y(0.0, 0.0, cfg.SHANK_INNER_EAR_Y0, cfg.SHANK_OUTER_EAR_Y1, 17.6, 21.6, -125.0, -75.0, steps=18)
    s_tab_l = rot_y(box(-6.0, 6.0, cfg.SHANK_OUTER_EAR_Y0, cfg.SHANK_OUTER_EAR_Y1, 10.0, 21.6), -100.0)
    s_tab_i = rot_y(box(-6.0, 6.0, cfg.SHANK_INNER_EAR_Y0, cfg.SHANK_INNER_EAR_Y1, 10.0, 21.6), -100.0)

    axle_z = -cfg.L_TIBIA
    tibia_y_mid = 0.5 * (cfg.TIBIA_BEAM_Y0 + cfg.TIBIA_BEAM_Y_MID)   # 103.2 mm
    # Smooth teardrop-tapered Satin White Tibia fairing (clipped to <=TIBIA_BEAM_Y_MID-0.1 so knee dome clears!)
    tibia_fairing = make_teardrop_fairing_z(
        y_center=tibia_y_mid, half_t_top=2.8, half_t_bot=2.8,
        z_top=-6.0, z_bot=axle_z - 16.0,
        rx_top=12.0, rx_mid=14.2, rx_bot=18.0, x_shift_mid=0.0,
    )
    tibia_fairing = tibia_fairing.common(box(-28.0, 28.0, cfg.TIBIA_BEAM_Y0, cfg.TIBIA_BEAM_Y_MID - 0.1, axle_z - 22.0, -4.0))
    axle_boss = cyl_y(0.0, axle_z, cfg.TIBIA_BEAM_Y0, cfg.TIBIA_BEAM_Y1, 19.0)
    shank_l = safe_fuse([s_out_ear, s_in_ear, s_bridge, s_tab_l, s_tab_i, tibia_fairing, axle_boss])
    shank_l = shank_l.cut(cyl_y(0.0, 0.0, cfg.SHANK_INNER_EAR_Y0 - 1.0, cfg.SHANK_OUTER_EAR_Y1 + 1.0,
                                cfg.PIN_OD / 2.0 + cfg.PIN_FIT_CLEAR))

    # Sleek Tire-Hugging Mud-Fender (Matte Charcoal, EXACT 6.0 mm uniform gap above Ø110 mm lugs!)
    p_stand = cfg.build_poses()["standing_roam"]
    fender_center_local = -(p_stand["q_hip_L"] + p_stand["q_knee_L"])
    fender_arc = make_arc_sector_y(0.0, axle_z, cfg.TIRE_Y0 - 1.2, cfg.TIRE_Y1 + 1.2,
                                   cfg.R_WHEEL + 6.0, cfg.R_WHEEL + 8.6,
                                   fender_center_local - 58.0, fender_center_local + 58.0, steps=32)
    stay_a = math.radians(fender_center_local)
    stay_top_x = (cfg.R_WHEEL + 6.4) * math.sin(stay_a)
    stay_top_z = axle_z + (cfg.R_WHEEL + 6.4) * math.cos(stay_a)
    sy0 = cfg.TIBIA_BEAM_Y_MID + 0.05   # 106.05 mm
    sy1 = cfg.TIRE_Y0 - 0.15            # 111.85 mm
    stay_pts = [
        V(-4.2, sy0, axle_z + 57.5),
        V(4.2, sy0, axle_z + 57.5),
        V(stay_top_x + 4.2, sy0, stay_top_z),
        V(stay_top_x - 4.2, sy0, stay_top_z),
        V(-4.2, sy0, axle_z + 57.5),
    ]
    stay_upper = Part.Face(Part.makePolygon(stay_pts)).extrude(V(0, sy1 - sy0, 0))
    stay_post = rounded_box(-4.2, 4.2, sy0, cfg.TIBIA_BEAM_Y_MID + 3.6, axle_z + 28.0, axle_z + 59.5, 1.8)
    fender_l = safe_fuse([fender_arc, stay_upper, stay_post])

    # Wheel hub motor stator (internal copper), outer rotor bell (charcoal), Ø110x32 mm tire (charcoal),
    # and Satin Pearl White sculpted hub cap (wheel_L_body — crisp 3-tone look!)
    stator_flange = cyl_y(0.0, 0.0, cfg.STATOR_FLANGE_Y0, cfg.STATOR_Y0 + 0.5, 14.0)
    stator_core = cyl_y(0.0, 0.0, cfg.STATOR_Y0, cfg.STATOR_Y1, cfg.HUB_STATOR_OD / 2.0)
    stator_l = safe_fuse([stator_flange, stator_core])

    rotor_outer = cyl_y(0.0, 0.0, cfg.ROTOR_Y0, cfg.ROTOR_Y1, cfg.HUB_ROTOR_OD / 2.0)
    rotor_cavity = cyl_y(0.0, 0.0, cfg.ROTOR_Y0 - 1.0, cfg.ROTOR_Y1 - 4.0, cfg.HUB_STATOR_OD / 2.0 + 0.25)
    rotor_l = rotor_outer.cut(rotor_cavity)

    base_r = cfg.R_WHEEL - 2.5
    tire_ring = cyl_y(0.0, 0.0, cfg.TIRE_Y0, cfg.TIRE_Y1, base_r).cut(
        cyl_y(0.0, 0.0, cfg.TIRE_Y0 - 1.0, cfg.TIRE_Y1 + 1.0, cfg.HUB_ROTOR_OD / 2.0 + 0.15)
    )
    lug_shapes = [tire_ring]
    for i in range(18):
        lug = rounded_box(-4.8, 4.8, cfg.TIRE_Y0 + 0.6, cfg.TIRE_Y1 - 0.6, base_r - 1.0, cfg.R_WHEEL, 1.2)
        lug_shapes.append(rot_y(lug, 360.0 * i / 18.0))
    tire_l = safe_fuse(lug_shapes)

    # Satin Pearl White contoured wheel cover cap (0.20 mm axial clearance from hub & tire!)
    w_cap_hub = cyl_y(0.0, 0.0, cfg.WHEEL_CAP_Y0, cfg.WHEEL_CAP_Y1, 35.8)
    w_cap_dome = make_dome_cap_y(0.0, 0.0, cfg.TIRE_Y1 + 0.15, cfg.TIRE_Y1 + 3.8, 41.0)
    # Recessed decorative center ring groove for refined industrial detail
    w_cap_l = safe_fuse([w_cap_hub, w_cap_dome]).cut(
        cyl_y(0.0, 0.0, cfg.TIRE_Y1 + 2.8, cfg.TIRE_Y1 + 4.5, 11.5)
    )

    leg_local_defs = {
        "drive_hip_pitch":        (hip_servo_l, "charcoal", "pelvis"),
        "hip_pitch_output_horn":  (hip_horn_l, "horn_alum", "thigh"),
        "hip_pitch_linkage_pin":  (hip_pin_l, "pin_brass", "thigh"),
        "hip_pitch_inner_pin":    (hip_inner_pin_l, "bearing_steel", "thigh"),
        "thigh":                  (thigh_l, "pearl_white", "thigh"),
        "knee_cowl":              (knee_cowl_part, "charcoal", "thigh"),
        "knee_shield":            (knee_shield_l, "pearl_white", "thigh"),
        "drive_knee_pitch":       (knee_servo_l, "charcoal", "thigh"),
        "knee_pitch_output_horn": (knee_horn_l, "horn_alum", "shank"),
        "knee_pitch_linkage_pin": (knee_pin_l, "pin_brass", "shank"),
        "knee_pitch_inner_pin":   (knee_inner_pin_l, "bearing_steel", "shank"),
        "shank":                  (shank_l, "pearl_white", "shank"),
        "wheel_fender":           (fender_l, "charcoal_soft", "shank"),
        "drive_wheel":            (stator_l, "stator_copper", "shank_axle"),
        "wheel_hub":              (rotor_l, "charcoal_soft", "wheel"),
        "wheel_wheel":            (tire_l, "charcoal", "wheel"),
        "wheel_body":             (w_cap_l, "pearl_white", "wheel"),
    }

    def canon(base: str, side: str) -> str:
        return {
            "drive_hip_pitch":        f"drive_hip_pitch_{side}",
            "hip_pitch_output_horn":  f"hip_pitch_{side}_output_horn",
            "hip_pitch_linkage_pin":  f"hip_pitch_{side}_linkage_pin",
            "hip_pitch_inner_pin":    f"hip_pitch_{side}_inner_pivot_pin",
            "thigh":                  f"thigh_{side}",
            "knee_cowl":              f"knee_pitch_{side}_servo_cowl",
            "knee_shield":            f"knee_pitch_{side}_shield",
            "drive_knee_pitch":       f"drive_knee_pitch_{side}",
            "knee_pitch_output_horn": f"knee_pitch_{side}_output_horn",
            "knee_pitch_linkage_pin": f"knee_pitch_{side}_linkage_pin",
            "knee_pitch_inner_pin":   f"knee_pitch_{side}_inner_pivot_pin",
            "shank":                  f"shank_{side}",
            "wheel_fender":           f"wheel_{side}_fender",
            "drive_wheel":            f"drive_wheel_{side}",
            "wheel_hub":              f"wheel_{side}_hub",
            "wheel_wheel":            f"wheel_{side}_wheel",
            "wheel_body":             f"wheel_{side}_body",
        }[base]

    meta: dict[str, str] = {}
    for side in ("L", "R"):
        for base, (sh, col, frame) in leg_local_defs.items():
            nm = canon(base, side)
            s = sh.copy() if side == "L" else mirror_y(sh)
            parts[nm] = (ensure_valid(nm, s), col)
            meta[nm] = f"{frame}_{side}"

    for nm in list(parts.keys()):
        if nm not in meta:
            meta[nm] = "kickstand" if nm.startswith(("kickstand_", "parking_stand")) else "pelvis"

    return parts, meta


def pose_pelvis_parts(local_parts: dict[str, tuple[Part.Shape, str]],
                      meta: dict[str, str], pose: dict) -> dict[str, tuple[Part.Shape, str]]:
    hip_z = pose["hip_z"]
    q_kick = cfg.kickstand_retract_angle_deg() if pose["q_kick"] == "retracted" else float(pose["q_kick"])
    out: dict[str, tuple[Part.Shape, str]] = {}
    for name, (sh, col) in local_parts.items():
        fr = meta[name]
        s = sh.copy()
        if fr == "pelvis" or fr.startswith("pelvis_"):
            s.translate(V(0, 0, hip_z))
        elif fr == "kickstand":
            s.rotate(V(0, 0, 0), V(0, 1, 0), q_kick)
            s.translate(V(cfg.KICK_PIVOT_X, 0.0, hip_z + cfg.KICK_PIVOT_Z))
        else:
            side = fr[-1]
            qh, qk = pose[f"q_hip_{side}"], pose[f"q_knee_{side}"]
            if fr.startswith("thigh_"):
                s.rotate(V(0, 0, 0), V(0, 1, 0), qh)
                s.translate(V(0, 0, hip_z))
            elif fr.startswith(("shank_axle_", "wheel_")):
                s.translate(V(0, 0, -cfg.L_TIBIA))
                s.rotate(V(0, 0, 0), V(0, 1, 0), qk)
                s.translate(V(0, 0, -cfg.L_FEMUR))
                s.rotate(V(0, 0, 0), V(0, 1, 0), qh)
                s.translate(V(0, 0, hip_z))
            elif fr.startswith("shank_"):
                s.rotate(V(0, 0, 0), V(0, 1, 0), qk)
                s.translate(V(0, 0, -cfg.L_FEMUR))
                s.rotate(V(0, 0, 0), V(0, 1, 0), qh)
                s.translate(V(0, 0, hip_z))
        out[name] = (s, col)
    return out


# ---------------------------------------------------------------------------
# Subassembly 2: Continuous Ø192 mm Egg Torso Core + Flush 360° Obsidian LiDAR Visor
# ---------------------------------------------------------------------------
def build_torso_parts() -> dict[str, tuple[Part.Shape, str]]:
    parts: dict[str, tuple[Part.Shape, str]] = {}
    H = cfg.TORSO_HEIGHT  # 120.0 mm

    # 1. Lower Waist Base Collar (Matte Charcoal continuous skirt flaring seamlessly from Pelvis into Obsidian visor!)
    base_solid = loft_smooth(cfg.TORSO_BASE_SECTIONS, power=2.0, n_pts=56)
    base_cav = loft_smooth([
        (88.5, 73.0,  1.90),
        (88.5, 80.5,  7.0),
        (88.5, 86.5, 14.0),
        (88.5, 89.5, 23.0),
    ], power=2.0, n_pts=56)
    waist_skirt = base_solid.cut(base_cav)

    # 2x Slim 4.0 mm Internal Aero-Ribs carrying 4-wire CAN + Power harness (<= 5.73° total rear shadow!)
    rib_solids = []
    for ang_deg in cfg.AERO_RIB_ANGLES_DEG:
        rad = math.radians(ang_deg)
        rcx = cfg.AERO_RIB_RADIUS * math.cos(rad)
        rcy = cfg.AERO_RIB_RADIUS * math.sin(rad)
        rib = rounded_box(-cfg.AERO_RIB_CHORD / 2.0, cfg.AERO_RIB_CHORD / 2.0,
                          -cfg.AERO_RIB_THICK / 2.0, cfg.AERO_RIB_THICK / 2.0,
                          1.95, 35.95, 1.5)
        rib.rotate(V(0, 0, 0), V(0, 0, 1), ang_deg)
        rib.translate(V(rcx, rcy, 0.0))
        rib_solids.append(rib)
    inner_visor_hull = loft_smooth([(84.8, 85.8, 0.0), (85.8, 86.8, 44.0)], power=2.0, n_pts=48)
    ribs_final = safe_fuse(rib_solids).common(inner_visor_hull)
    parts["torso_waist_aero_ribs"] = (ensure_valid("torso_waist_aero_ribs", ribs_final), "charcoal")

    # Flush 14 mm Glossy Obsidian 360-deg Optical Visor Band (Z_torso = 22.0 .. 36.0 mm, exact meridian continuity!)
    opt_outer = loft_smooth([(92.0, 93.0, cfg.OPTICAL_BAND_Z0), (92.0, 93.0, cfg.OPTICAL_BAND_Z1)], power=2.0, n_pts=64)
    opt_inner = loft_smooth([(89.6, 90.6, cfg.OPTICAL_BAND_Z0 - 0.5), (89.6, 90.6, cfg.OPTICAL_BAND_Z1 + 0.5)], power=2.0, n_pts=64)
    parts["torso_optical_band"] = (ensure_valid("torso_optical_band", opt_outer.cut(opt_inner)), "obsidian")

    # LD19 360-deg Mini-LiDAR mounted dead-center coaxially at (0, 0, Z_torso = 4.05..38.0)!
    ld_base = cyl_z(0.0, 0.0, cfg.LIDAR_Z0 + 0.05, cfg.LIDAR_Z0 + 21.0, cfg.LIDAR_OD / 2.0)
    ld_turret = cyl_z(0.0, 0.0, cfg.LIDAR_Z0 + 21.0, cfg.LIDAR_Z0 + cfg.LIDAR_H, cfg.LIDAR_OD / 2.0 - 0.5)
    parts["waist_lidar_ld19"] = (ensure_valid("waist_lidar_ld19", safe_fuse([ld_base, ld_turret])), "obsidian_solid")

    # 2. Continuous Satin Pearl White Upper Egg Torso Shell (Z_torso = 36..120, max OD = 192 mm!)
    egg_outer = loft_smooth(cfg.TORSO_UPPER_SECTIONS, power=2.0, n_pts=64)
    egg_inner = loft_smooth(cfg.TORSO_UPPER_INNER_SECTIONS, power=2.0, n_pts=64)
    egg_shell = egg_outer.cut(egg_inner)

    # Split cleanly at X = -22.0 mm into Front Shell (+X) & Removable Rear Service Shell (-X)!
    split_x = -22.0
    front_clip = box(split_x, 120.0, -120.0, 120.0, 35.8, H + 5.0)
    rear_clip = box(-120.0, split_x - 0.10, -120.0, 120.0, 36.15, H + 5.0)

    torso_front = egg_shell.common(front_clip)
    torso_rear = egg_shell.common(rear_clip)

    # --- Recessed Matte-Charcoal Top Circular Stewart Collar Bowl (open center for 6 tucked servos & horns!) ---
    # Slim rim ring R=59.0..61.3 at Z=113.5..119.5 (clears ALL 6 ball_base spheres R<=57.1 & mics Z<=111.0!)
    dish_outer = loft_smooth([(61.3, 62.8, 113.5), (61.3, 62.8, 119.5)], power=2.0, n_pts=56)
    dish_inner = loft_smooth([(59.0, 60.0, 113.0), (59.0, 60.0, 120.5)], power=2.0, n_pts=56)
    dish_rim = dish_outer.cut(dish_inner)
    # Recessed bowl inner shelf supporting 6 hidden Stewart servos (R=4.45..36.0, Z=108.0..110.0)
    dish_floor = cyl_z(0.0, 0.0, 108.0, 110.0, 36.0).cut(cyl_z(0.0, 0.0, 107.0, 111.0, 4.45))
    # 3 slim radial webs strictly below mic height (Z=107.6..109.2) linking floor cleanly out to shell rim
    dish_webs = []
    for ang_deg in (0.0, 120.0, 240.0):
        web = rounded_box(34.0, 60.8, -2.5, 2.5, 107.6, 109.2, 0.6)
        web.rotate(V(0, 0, 0), V(0, 0, 1), ang_deg)
        dish_webs.append(web)
    # Vertical perimeter risers at 120°/240° (away from mic_F at 0°!) joining webs cleanly up to rim Z=113.6
    for ang_deg in (120.0, 240.0):
        riser = rounded_box(59.2, 60.8, -2.2, 2.2, 108.8, 114.0, 0.6)
        riser.rotate(V(0, 0, 0), V(0, 0, 1), ang_deg)
        dish_webs.append(riser)
    dish_solid = safe_fuse([dish_rim, dish_floor, *dish_webs])
    dish_cav = loft_smooth([(59.0, 60.0, 115.5), (59.2, 60.2, 120.5)], power=2.0, n_pts=56)
    parts["torso_collar_dish"] = (ensure_valid("torso_collar_dish", dish_solid), "charcoal_soft")

    # --- Front Companion Features ---
    # 1) Flush Surface-Contoured Curved Pill Tummy LED Inlay (Soft Warm Amber #FFB347, ZERO deep trench!)
    pill_box = safe_fuse([
        box(70.0, 110.0, -10.5, 10.5, 56.0, 74.0),
        cyl_x(0.0, 74.0, 70.0, 110.0, 10.5),
        cyl_x(0.0, 56.0, 70.0, 110.0, 10.5),
    ])
    torso_front = torso_front.cut(pill_box)
    # Exact outer-surface boolean common (recessed crisp 0.25 mm bezel seam inside outer egg curvature!)
    led_outer_env = loft_smooth([(91.75, 92.75, 36.0), (93.25, 94.25, 44.0), (94.75, 95.75, 62.0), (90.25, 91.75, 86.0)],
                                power=2.0, n_pts=64)
    led_inner_env = loft_smooth([(89.2, 90.2, 36.0), (90.7, 91.7, 44.0), (92.2, 93.2, 62.0), (87.7, 89.2, 86.0)],
                                power=2.0, n_pts=64)
    led_pill_cut = safe_fuse([
        box(70.0, 110.0, -10.2, 10.2, 56.0, 74.0),
        cyl_x(0.0, 74.0, 70.0, 110.0, 10.2),
        cyl_x(0.0, 56.0, 70.0, 110.0, 10.2),
    ])
    led_inlay = led_pill_cut.common(led_outer_env).cut(led_inner_env)
    parts["torso_tummy_led"] = (ensure_valid("torso_tummy_led", led_inlay), "amber_led")

    # 2) Subtle Micro-Perforated Speaker Grille (3 staggered rows of Ø1.6 mm pinholes — NO mail-slot bars!)
    for row_z, cols in ((92.5, 5), (96.5, 7), (100.5, 5)):
        for i in range(cols):
            py = (i - (cols - 1) / 2.0) * 4.4
            torso_front = torso_front.cut(cyl_x(py, row_z, 68.0, 102.0, 0.95))
    speaker_driver = cyl_x(0.0, 96.5, 60.8, 71.3, 10.5)
    parts["torso_speaker"] = (ensure_valid("torso_speaker", speaker_driver), "charcoal")

    # 3) Blended L/R Shoulder Mounting Bosses (smooth R8+ flared root loft -> flat Ø34 mm Matte Charcoal mount pad!)
    sh_blend_l = loft_smooth([(24.0, 24.0, 79.5), (20.5, 20.5, 86.0), (17.5, 17.5, 93.2)], power=2.0, n_pts=32)
    sh_blend_l.rotate(V(0, 0, 0), V(1, 0, 0), -90.0)   # Z -> +Y!
    sh_blend_l.translate(V(cfg.SHOULDER_BOSS_X, 0.0, cfg.SHOULDER_BOSS_Z))
    sh_blend_l = sh_blend_l.cut(cyl_y(cfg.SHOULDER_BOSS_X, cfg.SHOULDER_BOSS_Z, 78.0, 96.0, 5.5))
    for k in range(4):
        a = math.radians(45.0 + 90.0 * k)
        sh_blend_l = sh_blend_l.cut(cyl_y(cfg.SHOULDER_BOSS_X + 12.5 * math.cos(a),
                                          cfg.SHOULDER_BOSS_Z + 12.5 * math.sin(a),
                                          84.0, 96.0, 1.7))
    sh_blend_r = mirror_y(sh_blend_l)

    # 4) 4x 90-deg spaced INMP441 Collar Mic Ports (flush Ø2.8 mm acoustic pinholes + compact internal discs)
    mic_specs = [
        ("F",  1,  0,  59.55,   0.0, 110.2),
        ("L",  0,  1,   0.0,  60.95, 110.2),
        ("R",  0, -1,   0.0, -60.95, 110.2),
        ("B", -1,  0, -59.55,   0.0, 110.2),
    ]
    for tag, dx, dy, mx, my, mz in mic_specs:
        if dx != 0:
            port = cyl_x(my, mz, mx + dx * 0.5, mx + dx * 18.0, 1.4) if dx > 0 else cyl_x(my, mz, mx + dx * 18.0, mx + dx * 0.5, 1.4)
            mod = rounded_box(mx - 4.0, mx + 4.0, my - 4.2, my + 4.2, mz - 0.8, mz + 0.8, 1.5)
        else:
            port = cyl_y(mx, mz, my + dy * 0.5, my + dy * 18.0, 1.4) if dy > 0 else cyl_y(mx, mz, my + dy * 18.0, my + dy * 0.5, 1.4)
            mod = rounded_box(mx - 4.2, mx + 4.2, my - 4.0, my + 4.0, mz - 0.8, mz + 0.8, 1.5)
        if mx >= split_x:
            torso_front = torso_front.cut(port)
        else:
            torso_rear = torso_rear.cut(port)
        parts[f"mic_inmp441_{tag}"] = (ensure_valid(f"mic_inmp441_{tag}", mod), "pin_brass")

    # 5) Internal Board 2 Bulkhead & 4x M3 Standoffs (shifted back -6 mm & lowered to Z=41..106 -> clears Stewart horns & bowl!)
    bh_left = box(-21.0, -17.5, 36.0, 88.0, 40.0, 106.5)
    bh_right = box(-21.0, -17.5, -88.0, -36.0, 40.0, 106.5)
    bh_top = box(-21.0, -17.5, -45.0, 45.0, 97.5, 106.5)
    bh_bot = box(-21.0, -17.5, -45.0, 45.0, 40.0, 52.0)
    bulkhead = safe_fuse([bh_left, bh_right, bh_top, bh_bot]).common(egg_outer)
    pcb2_z0 = 41.0
    pcb2_cz = pcb2_z0 + cfg.PCB2_H / 2.0
    so2 = [cyl_x(sy * 38.5, pcb2_cz + sz * 28.5, -17.45, -17.45 + cfg.STANDOFF_H, cfg.STANDOFF_OD / 2.0)
           for sy in (-1, 1) for sz in (-1, 1)]
    parts["torso_pcb2_standoffs"] = (ensure_valid("torso_pcb2_standoffs", safe_fuse(so2)), "pin_brass")
    pcb2_x0 = -17.45 + cfg.STANDOFF_H + cfg.BOLT_MATE_GAP
    pcb2 = box(pcb2_x0, pcb2_x0 + cfg.PCB2_T, -cfg.PCB2_W / 2.0, cfg.PCB2_W / 2.0, pcb2_z0, pcb2_z0 + cfg.PCB2_H)
    esp2 = box(pcb2_x0 + 1.6, pcb2_x0 + 5.0, -10.0, 10.0, pcb2_cz - 10.0, pcb2_cz + 10.0)
    parts["torso_pcb_board2"] = (ensure_valid("torso_pcb_board2", safe_fuse([pcb2, esp2])), "pcb_dark")

    # 6) Internal M3 split-seam bosses (6x joining Front & Rear shells!)
    bosses_f = [cyl_x(side * 80.0, bz, split_x, split_x + 7.0, 4.0) for side in (-1, 1) for bz in (54.0, 76.0, 96.0)]
    bosses_r = [cyl_x(side * 80.0, bz, split_x - 7.1, split_x - 0.1, 4.0) for side in (-1, 1) for bz in (54.0, 76.0, 96.0)]

    # --- Smooth Contoured Rear Collar Carry-Handle Recess (90 x 28 x 22 mm, R7 mm sculpted scoop!) ---
    scoop_cut = rounded_box(-105.0, -56.0, -45.0, 45.0, 82.0, 104.0, 8.0)
    torso_rear = torso_rear.cut(scoop_cut)
    pocket_outer = rounded_box(-86.0, -51.5, -49.5, 49.5, 77.5, 108.5, 8.5)
    pocket_inner = rounded_box(-105.0, -56.0, -45.0, 45.0, 82.0, 104.0, 8.0)
    pocket_housing = pocket_outer.cut(pocket_inner).common(egg_outer).common(rear_clip)
    ribs = safe_fuse([
        box(-84.0, -51.5, -2.25, 2.25, 48.0, 78.0),
        box(-84.0, -51.5, 28.0, 32.5, 48.0, 78.0),
        box(-84.0, -51.5, -32.5, -28.0, 48.0, 78.0),
    ]).common(egg_outer).common(rear_clip)
    # Contoured smooth handle lip strictly clipped to egg outer curve (ZERO protruding ears!)
    grip_bar = rounded_box(-80.0, -68.0, -44.0, 44.0, 99.0, 105.5, 3.0).common(egg_outer).common(rear_clip)

    dish_top_cut = loft_smooth([(61.55, 63.05, 113.2), (61.55, 63.05, 121.0)], power=2.0, n_pts=56)
    torso_main = safe_fuse([torso_front, sh_blend_l, sh_blend_r, bulkhead, *bosses_f]).cut(dish_cav).cut(dish_top_cut)
    parts["torso_waist_skirt"] = (ensure_valid("torso_waist_skirt", waist_skirt), "charcoal")
    parts["torso"] = (ensure_valid("torso", torso_main), "pearl_white")
    parts["torso_rear_service_shell"] = (
        ensure_valid("torso_rear_service_shell", safe_fuse([torso_rear, pocket_housing, ribs, grip_bar, *bosses_r]).cut(dish_cav).cut(dish_top_cut)),
        "pearl_rear",
    )
    return parts


def pose_torso_parts(local_parts: dict[str, tuple[Part.Shape, str]], hip_z: float) -> dict[str, tuple[Part.Shape, str]]:
    dz = hip_z + cfg.TORSO_Z_BASE
    return {nm: (trans(sh, 0.0, 0.0, dz), col) for nm, (sh, col) in local_parts.items()}


# ---------------------------------------------------------------------------
# Save & export helpers
# ---------------------------------------------------------------------------
def save_fcstd(path: Path, doc_name: str, parts: dict[str, tuple[Part.Shape, str]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    doc = App.newDocument(doc_name)
    cmap = {}
    bounds = App.BoundBox()
    for name, (shape, col_key) in parts.items():
        obj = doc.addObject("Part::Feature", name)
        obj.Shape = shape
        cmap[name] = cfg.COLORS[col_key]
        bounds.add(shape.BoundBox)
    doc.recompute()
    doc.saveAs(str(path))
    App.closeDocument(doc_name)
    inject_gui_colors(path, cmap, bounds)


def export_step_and_stl(parts: dict[str, tuple[Part.Shape, str]], stem: str, out_dir: Path, write_step: bool = True) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    if write_step:
        Part.makeCompound([sh for sh, _ in parts.values()]).exportStep(str(out_dir / f"{stem}.step"))
    stl_dir = out_dir / f"{stem}_stl"
    stl_dir.mkdir(parents=True, exist_ok=True)
    cidx = {}
    for name, (sh, ck) in parts.items():
        sh.exportStl(str(stl_dir / f"{name}.stl"), 0.30)
        cidx[name] = {"color_key": ck, "rgba": list(cfg.COLORS[ck])}
    (stl_dir / "part_colors.json").write_text(json.dumps(cidx, indent=2), encoding="utf-8")


def main() -> None:
    print("[Pass 1A v2] Building sculpted Pelvis Pod & 7-DOF teardrop legs...", flush=True)
    pelvis_local, pelvis_meta = build_pelvis_parts()
    poses = cfg.build_poses()
    pelvis_stand = pose_pelvis_parts(pelvis_local, pelvis_meta, poses["standing_roam"])
    save_fcstd(cfg.PELVIS_FCSTD, "ALICE_Pelvis_And_Legs", pelvis_stand)
    print(f"  Saved {cfg.PELVIS_FCSTD} ({len(pelvis_stand)} solids)", flush=True)

    print("[Pass 1A v2] Building continuous Ø192 mm Egg Torso Core...", flush=True)
    torso_local = build_torso_parts()
    save_fcstd(cfg.TORSO_FCSTD, "ALICE_Torso_Core", torso_local)
    print(f"  Saved {cfg.TORSO_FCSTD} ({len(torso_local)} solids)", flush=True)

    print("[Pass 1A v2] Building combined standing assembly & exports...", flush=True)
    torso_stand = pose_torso_parts(torso_local, poses["standing_roam"]["hip_z"])
    combined_stand = {**pelvis_stand, **torso_stand}
    save_fcstd(cfg.ASSEMBLY_FCSTD, "ALICE_Pass1A_Assembly", combined_stand)
    print(f"  Saved {cfg.ASSEMBLY_FCSTD} ({len(combined_stand)} solids)", flush=True)

    export_step_and_stl(combined_stand, "ALICE_Pass1A_v2_Standing", cfg.EXPORT_DIR, write_step=True)
    for pose_key, stem, do_step in (
        ("parked_0w_kickstand", "ALICE_Pass1A_v2_Parked0W", True),
        ("slope_leveling_max",  "ALICE_Pass1A_v2_SlopeMax", False),
        ("fold_to_carry",       "ALICE_Pass1A_v2_FoldCarry", True),
    ):
        comb = {**pose_pelvis_parts(pelvis_local, pelvis_meta, poses[pose_key]),
                **pose_torso_parts(torso_local, poses[pose_key]["hip_z"])}
        export_step_and_stl(comb, stem, cfg.EXPORT_DIR, write_step=do_step)
        print(f"  Exported {stem}", flush=True)

    print("[Pass 1A v2] Build complete.", flush=True)


if __name__ == "__main__":
    main()
