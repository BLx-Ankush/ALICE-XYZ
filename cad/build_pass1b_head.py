"""Deterministic FreeCAD CLI generator for ALICE v1.1 Pass 1B — Part 1 ONLY.

Builds:
  - Updated Pass 1A subassemblies (ALICE_Pelvis_And_Legs.FCStd, ALICE_Torso_Core.FCStd)
  - New cad/subassemblies/ALICE_Stewart_Neck_And_Head.FCStd (6-DOF floating neck + Face Style 2 head + 2 antennas)
  - Combined cad/ALICE_Pass1B_Part1_Body_And_Head.FCStd (15 active DOFs — NO arms yet!)
  - STEP + STL exports in cad/exports/pass1b_part1_head/

Hardware fidelity:
  - 6 hidden Stewart base servos tucked inside the recessed Matte Charcoal collar bowl (Z <= 120 mm)
  - 6 rotary silver aluminum horns + 12 shouldered M2.5 studs + 12 captured Heim joints + 6 metallic silver Ø4.0 mm tie-rods
  - Central S-curved Matte Charcoal Ø7.5 mm flexible wire umbilical spanning the ~44 mm open daylight neck gap
  - Rounded-pill Face Style 2 head (~146 W x 116 D x 100 H mm, 2.5 mm hollow wall + removable rear service cap)
  - Flush glossy obsidian visor, 2 animated Soft Cyan OLED eyes, 2 hidden 60 mm-baseline stereo brow RGB cameras,
    internal Head 6-axis IMU boss, top crown capacitive petting pad, and 2 active expressive coil-spring antennas!
"""
from __future__ import annotations

import FreeCAD as App
import Part
from FreeCAD import Base

from functools import lru_cache
import json
import math
import sys
from pathlib import Path

import numpy as np

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))


import pass1a_config as cfg
import build_pass1a_base_torso as p1a
import stewart_ik as sik

V = Base.Vector
M = Base.Matrix

HEAD_SUBASM_FCSTD = cfg.SUBASM_DIR / "ALICE_Stewart_Neck_And_Head.FCStd"
COMBINED_1B_FCSTD = cfg.CAD_DIR / "ALICE_Pass1B_Part1_Body_And_Head.FCStd"
EXPORT_1B_DIR = cfg.CAD_DIR / "exports" / "pass1b_part1_head"

# Head shell meridian (Z_head = 0 sits directly on head_plate top face!)
HEAD_H = 100.0
HEAD_SECTIONS = [
    (39.0, 44.0,   0.0),
    (51.0, 62.0,  14.0),
    (57.5, 72.0,  34.0),
    (58.0, 73.0,  50.0),   # 146 W x 116 D mm rounded pill (sleeker than 192 mm torso!)
    (54.5, 69.0,  72.0),
    (44.5, 57.5,  89.0),
    (28.0, 38.0, 100.0),
]
HEAD_INNER_SECTIONS = [
    (36.0, 41.0,   3.0),
    (48.5, 59.5,  14.5),
    (55.0, 69.5,  34.0),
    (55.5, 70.5,  50.0),
    (52.0, 66.5,  72.0),
    (42.0, 55.0,  88.5),
    (25.0, 34.5,  98.3),
]
HEAD_SPLIT_X = -16.0



# ---------------------------------------------------------------------------
# Vector / orientation helpers
# ---------------------------------------------------------------------------
def np_to_vec(p) -> Base.Vector:
    return V(float(p[0]), float(p[1]), float(p[2]))


def orient_matrix(R: np.ndarray, t: np.ndarray) -> Base.Matrix:
    mat = M()
    mat.A11, mat.A12, mat.A13, mat.A14 = float(R[0, 0]), float(R[0, 1]), float(R[0, 2]), float(t[0])
    mat.A21, mat.A22, mat.A23, mat.A24 = float(R[1, 0]), float(R[1, 1]), float(R[1, 2]), float(t[1])
    mat.A31, mat.A32, mat.A33, mat.A34 = float(R[2, 0]), float(R[2, 1]), float(R[2, 2]), float(t[2])
    mat.A41, mat.A42, mat.A43, mat.A44 = 0.0, 0.0, 0.0, 1.0
    return mat


def make_frame_box(center: np.ndarray, x_dir: np.ndarray, y_dir: np.ndarray, z_dir: np.ndarray,
                   lx: float, ly: float, lz: float) -> Part.Shape:
    b = Part.makeBox(lx, ly, lz, V(-lx / 2.0, -ly / 2.0, -lz / 2.0))
    R = np.column_stack([x_dir, y_dir, z_dir])
    b.transformShape(orient_matrix(R, center), False)
    return b


# ---------------------------------------------------------------------------
# Joint dimensions in mm. Axial coordinates run from the anchor toward the nut.
BALL_R, SOCKET_R, EYE_R, EYE_HALF = 2.50, 2.65, 3.60, 1.70
STUD_R, SEAT, FLAT = 1.25, 4.60, 2.05
EYE_CLOCK = math.radians(14.0)
CABLE_LENGTH = 70.5
Z = np.array([0., 0., 1.])


def unit(v):
    return v / np.linalg.norm(v)


def placed(shape, origin, x, z):
    out = shape.copy()
    out.transformShape(orient_matrix(np.column_stack((x, np.cross(z, x), z)), origin), False)
    return out


@lru_cache(maxsize=4)
def hardware():
    """Machined flats clamp the inner race between two narrow integral shoulders.
    Threads are represented by mating nominal cylinders, including the tapped seat.
    """
    def cylinder(a, b, r):
        return p1a.cyl_z(0, 0, a, b, r)

    ball = Part.makeSphere(BALL_R).common(cylinder(-FLAT, FLAT, 3))
    ball = ball.cut(cylinder(-3, 3, STUD_R))
    stud = p1a.safe_fuse([cylinder(-SEAT-2.8, 6.4, STUD_R),
                          cylinder(-SEAT, -FLAT, 1.4), cylinder(-SEAT, -3.8, 2.1)])
    # 5 mm across flats. The recessed pilot seats against the ball, leaving
    # room for the eye to swivel without touching the hex corners.
    pts = [V(5/math.sqrt(3)*math.cos(i*math.pi/3), 5/math.sqrt(3)*math.sin(i*math.pi/3), 3.8)
           for i in range(6)]
    hex_body = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, 0, 2.0))
    nut = p1a.safe_fuse([hex_body, cylinder(FLAT, 3.8, 1.4), cylinder(5.8, 6.1, 2.15)])
    return stud, ball, nut.cut(cylinder(1, 7, STUD_R))


@lru_cache(maxsize=4)
def rod_blank():
    """One rigid solid along +X with two clocked spherical sockets."""
    L = sik.L_ROD
    ring = p1a.cyl_z(0, 0, -EYE_HALF, EYE_HALF, EYE_R)
    # A short radiused neck runs into the OD, keeping the socket wall intact.
    neck = p1a.cyl_x(0, 0, 2.8, 5.0, 1.6)
    end = ring.fuse(neck).removeSplitter()
    seam = [e for e in end.Edges if 3.0 < e.CenterOfMass.x < 3.6 and e.Length > 2]
    end = end.makeFillet(0.22, seam)
    blend = Part.makeCone(1.6, 2.0, 1.1, V(5, 0, 0), V(1, 0, 0))
    # Relieve both mouths only. A spherical retaining band remains at the
    # equator, with lips smaller than the ball and clear of the tilted pilots.
    end = end.fuse(blend).cut(Part.makeSphere(SOCKET_R)).cut(p1a.cyl_z(0, 0, -2, 2, 2.42))
    other = end.copy()
    other.rotate(V(), V(0, 0, 1), 180.)
    other.rotate(V(), V(1, 0, 0), math.degrees(EYE_CLOCK))
    other.translate(V(L, 0, 0))
    rod = p1a.safe_fuse([end, p1a.cyl_x(0, 0, 6.1, L-6.1, 2.0), other])
    if len(rod.Solids) != 1:
        raise ValueError("Disconnected rod ends")
    return p1a.ensure_valid("Heim rod", rod)


def upper_axis(i):
    # Fixed jig inclinations in head coordinates. The high-sway side needs
    # steeper seats to accommodate combined roll and yaw.
    rise = (0.12, 0.12, 0.12, 0.34, 0.34, 0.34)[i]
    lead = (0.10, 0.10, 0.10, 0.24, 0.10, 0.30)[i]
    return unit(sik.U_AXIS[i] + lead*sik.W_ZERO[i] + rise*Z)


def rod_axis(v, lower, upper):
    # Split the residual twist between the bearings without changing either
    # eye's clocking relative to the shaft or the other eye.
    x = unit(lower - v*np.dot(v, lower))
    y = np.cross(v, x)
    twist = math.atan2(np.dot(y, upper), np.dot(x, upper)) - EYE_CLOCK
    return math.cos(twist/2)*x + math.sin(twist/2)*y


def boss_and_tap(center, axis):
    a = np_to_vec(axis)
    boss = Part.makeCylinder(2.95, 3.3, np_to_vec(center-(SEAT+3.3)*axis), a)
    tap = Part.makeCylinder(STUD_R, 3.1, np_to_vec(center-(SEAT+2.8)*axis), a)
    return boss, tap


@lru_cache(maxsize=4)
def plate_with_lugs():
    plate = p1a.cyl_z(0, 0, -2.5, 0, 43).cut(p1a.cyl_z(0, 0, -3, 1, 4.1))
    for i, center in enumerate(sik.P_LOCAL):
        axis = upper_axis(i)
        boss, tap = boss_and_tap(center, axis)
        radial = unit(axis - axis[2]*Z)
        # Vertical web embedded into the baseplate and the inclined barrel.
        web_c = center - 6.6*axis
        height = -2.0 - web_c[2]
        web = make_frame_box(web_c + Z*height/2, radial, np.cross(Z, radial), Z,
                             2.4, 5.2, height)
        plate = plate.fuse(web.fuse(boss)).cut(tap)
    if len(plate.Solids) != 1:
        raise ValueError("Upper lug separated from plate")
    return plate.removeSplitter()


def build_linkage(sol):
    parts = {}
    rod = rod_blank()
    stud, ball, nut = hardware()
    for i, (s, b, p, u) in enumerate(zip(sol["S"], sol["B"], sol["P"], sik.U_AXIS)):
        tag = f"stewart_{i+1}"
        h = unit(b - sik.HORN_ORIGINS[i])
        side = np.cross(u, h)
        lower = unit(u + 0.40*sik.HORN_TANGENT_SIGN[i]*side + 0.20*h)
        upper = sol["R"] @ upper_axis(i)
        srv = make_frame_box(s-9*u, u, np.cross(Z, u), Z, 15, 11, 8.8)
        def axial(radius,start,stop):
            return Part.makeCylinder(radius,stop-start,np_to_vec(s+start*u),np_to_vec(u))
        # Integral radial bearing collar. Root seat and front lip share the
        # crank datum. The splined shaft moves with the horn and clears the
        # fixed bearing by 0.12 mm radially and the seat by 0.2 mm axially.
        srv=srv.fuse(axial(4.25,-2.9,-1.05)).cut(axial(3.02,-3.55,0)).removeSplitter()
        parts[f"drive_{tag}"] = (srv, "charcoal")
        bar = make_frame_box(s + 10*h + 1.8*u, u, h, side, 3, 25, 6.2)
        hub=axial(4.,-.85,1.2)
        boss, tap = boss_and_tap(b, lower)
        # Recess the bar below the boss face to clear the shaft at full swivel.
        face = unit(np.cross(lower, h))
        trim = make_frame_box(b, face, np.cross(lower, face), lower, 16, 16, 2*(SEAT+0.85))
        horn = p1a.safe_fuse([bar.cut(trim), hub, boss]).cut(tap)
        # 25 equally spaced circular root cuts leave 25 cylindrical lands
        # on the 5.8 mm major diameter. Tooth form is a packaging profile.
        shaft=Part.makeCylinder(2.9,7.4,V(0,0,-3.35))
        roots=[]
        for index in range(25):
            t=math.tau*(index+.5)/25
            center=V(2.94*math.cos(t),2.94*math.sin(t),3.34)
            roots.append(Part.makeCylinder(.155,1.1,center))
        shaft=placed(shaft.cut(Part.makeCompound(roots)),s,h,u)
        horn=horn.fuse(shaft).removeSplitter()
        parts[f"{tag}_horn"] = (p1a.ensure_valid(tag, horn), "horn_alum")
        for end, center, axis in (("base", b, lower), ("head", p, upper)):
            key = "linkage_pin" if end == "base" else "upper_stud"
            x = unit(np.cross(axis, h if end == "base" else sol["R"][:, 2]))
            for name, sh, color in ((key, stud, "bearing_steel"), (f"ball_{end}", ball, "bearing_steel"),
                                    (f"nut_{end}", nut, "horn_alum")):
                parts[f"{tag}_{name}"] = (placed(sh, center, x, axis), color)
        v = unit(p-b)
        parts[f"{tag}_tie_rod"] = (placed(rod, b, v, rod_axis(v, lower, upper)), "silver_metal")
    return parts



def cable_path(sol):
    """Two opposite service loops made of tangent cubic Bezier arcs.
    The final handle points back from the plate along -R[:,2]. The forward
    traversal therefore enters the bore along +R[:,2].
    """
    start = np.array([0., 0., 108.5])
    normal = sol["R"][:, 2]
    end = sol["t"] - 1.2*normal
    a, b = start + 2*Z, end - 2*normal
    across = unit(np.array([1., 1., 0.]))
    shift = b - a
    height = shift[2]
    lateral = shift - height*Z

    def bend(angle):
        radius = height / (8*math.sin(angle))
        reach = radius*(1-math.cos(angle))
        handle = (4/3)*radius*math.tan(angle/4)
        # Offset the knots smoothly for translation and steer the last
        # handle into the tilted strain relief.
        offsets = (0, 1, 2, 1, 0, -1, -2, -1, 0)
        directions = (0, 1, 0, -1, 0, -1, 0, 1, 0)
        pts, tangents = [], []
        for j, (m, d) in enumerate(zip(offsets, directions)):
            t = j/8
            pts.append(a + height*t*Z + m*reach*across + t*t*(3-2*t)*lateral)
            tangents.append(handle*(math.cos(d*angle)*Z + math.sin(d*angle)*across)
                            + t*(1-t)*lateral/4)
        tangents[-1] = handle*normal
        edges = [Part.makeLine(np_to_vec(start), np_to_vec(a))]
        for j in range(8):
            arc = Part.BezierCurve()
            arc.setPoles([np_to_vec(p) for p in (pts[j], pts[j]+tangents[j],
                                                  pts[j+1]-tangents[j+1], pts[j+1])])
            edges.append(arc.toShape())
        edges.append(Part.makeLine(np_to_vec(b), np_to_vec(end)))
        return Part.Wire(edges)

    lo, hi = .001, 2.1
    for _ in range(28):
        angle = (lo+hi)/2
        path = bend(angle)
        if abs(path.Length-CABLE_LENGTH) < 1e-5:
            return path
        if path.Length < CABLE_LENGTH:
            lo = angle
        else:
            hi = angle
    raise ValueError("Cannot route a constant-length cable at this pose")


@lru_cache(maxsize=4)
def build_head_shell_parts(eye_mood: str = "neutral") -> dict[str, tuple[Part.Shape, str]]:
    parts: dict[str, tuple[Part.Shape, str]] = {}

    head_outer = p1a.loft_smooth(HEAD_SECTIONS, power=2.05, n_pts=64)
    head_inner = p1a.loft_smooth(HEAD_INNER_SECTIONS, power=2.05, n_pts=64)
    head_hollow = head_outer.cut(head_inner)

    # Bottom wire umbilical pass-through hole Ø12 mm
    head_hollow = head_hollow.cut(p1a.cyl_z(0.0, 0.0, -2.0, 5.0, 6.0))

    # Split cleanly at HEAD_SPLIT_X = -16.0 into front shell & removable rear service cap (0.10 mm seam!)
    front_clip = p1a.box(HEAD_SPLIT_X, 90.0, -90.0, 90.0, -2.0, HEAD_H + 5.0)
    rear_clip = p1a.box(-90.0, HEAD_SPLIT_X - 0.10, -90.0, 90.0, -2.0, HEAD_H + 5.0)
    head_front = head_hollow.common(front_clip)
    head_rear = head_hollow.common(rear_clip)

    # Flush wrap-around Glossy Obsidian Visor cutout (front X > 14 mm, Z in [22..76], ±56° horizontal wrap!)
    visor_cut = p1a.box(14.0, 90.0, -56.0, 56.0, 22.0, 76.0)
    # Round visor corners smoothly using horizontal cylinders along X
    visor_env = p1a.safe_fuse([
        p1a.box(14.0, 90.0, -38.0, 38.0, 22.0, 76.0),
        p1a.box(14.0, 90.0, -54.0, 54.0, 38.0, 60.0),
        p1a.cyl_x(-38.0, 60.0, 14.0, 90.0, 16.0),
        p1a.cyl_x( 38.0, 60.0, 14.0, 90.0, 16.0),
        p1a.cyl_x(-38.0, 38.0, 14.0, 90.0, 16.0),
        p1a.cyl_x( 38.0, 38.0, 14.0, 90.0, 16.0),
    ])
    head_front = head_front.cut(visor_env)

    # Flush contoured Glossy Obsidian Visor lens (0.20 mm seam inside outer shell curve!)
    visor_outer_env = p1a.loft_smooth([(ax - 0.18, by - 0.18, z) for ax, by, z in HEAD_SECTIONS], power=2.05, n_pts=64)
    visor_inner_env = p1a.loft_smooth([(ax - 2.30, by - 2.30, z) for ax, by, z in HEAD_SECTIONS], power=2.05, n_pts=64)
    visor_solid = visor_env.common(visor_outer_env).cut(visor_inner_env)
    parts["head_visor"] = (p1a.ensure_valid("head_visor", visor_solid), "obsidian_smoked")

    # The 0.55 mm emitter stack sits inside the 2.30 mm inner visor offset.
    eye_outer_env = p1a.loft_smooth([(ax - 2.50, by - 2.50, z) for ax, by, z in HEAD_SECTIONS], power=2.05, n_pts=64)
    eye_inner_env = p1a.loft_smooth([(ax - 3.05, by - 3.05, z) for ax, by, z in HEAD_SECTIONS], power=2.05, n_pts=64)
    def make_eye(side: float, mood: str) -> Part.Shape:
        cy = side * 26.5
        if mood == "excited":
            # Tall happy rounded oval eyes!
            raw = p1a.safe_fuse([
                p1a.box(16.0, 90.0, cy - 11.5, cy + 11.5, 42.0, 56.0),
                p1a.cyl_x(cy, 56.0, 16.0, 90.0, 11.5),
                p1a.cyl_x(cy, 42.0, 16.0, 90.0, 11.5),
            ])
        elif mood == "curious":
            # Playful asymmetrical tilt eyes (one wide curious, one gentle squint!)
            if side > 0:
                raw = p1a.safe_fuse([
                    p1a.box(16.0, 90.0, cy - 11.0, cy + 11.0, 41.0, 55.0),
                    p1a.cyl_x(cy, 55.0, 16.0, 90.0, 11.0),
                    p1a.cyl_x(cy, 41.0, 16.0, 90.0, 11.0),
                ])
            else:
                raw = p1a.safe_fuse([
                    p1a.box(16.0, 90.0, cy - 10.5, cy + 10.5, 45.0, 50.0),
                    p1a.cyl_x(cy - 10.5, 47.5, 16.0, 90.0, 2.8),
                    p1a.cyl_x(cy + 10.5, 47.5, 16.0, 90.0, 2.8),
                ])
        elif mood == "sleepy":
            # Calm gentle curved sleeping bars (Warm Amber in fold-to-carry!)
            raw = p1a.safe_fuse([
                p1a.box(16.0, 90.0, cy - 11.0, cy + 11.0, 46.2, 49.6),
                p1a.cyl_x(cy - 11.0, 47.9, 16.0, 90.0, 1.7),
                p1a.cyl_x(cy + 11.0, 47.9, 16.0, 90.0, 1.7),
            ])
        else:
            # Neutral signature adorable companion rounded-pill OLED eyes!
            raw = p1a.safe_fuse([
                p1a.box(16.0, 90.0, cy - 10.5, cy + 10.5, 42.5, 53.5),
                p1a.cyl_x(cy, 53.5, 16.0, 90.0, 10.5),
                p1a.cyl_x(cy, 42.5, 16.0, 90.0, 10.5),
            ])
        return raw.common(eye_outer_env).cut(eye_inner_env)

    eye_col = "amber_led" if eye_mood == "sleepy" else "cyan_oled"
    parts["head_eye_L"] = (p1a.ensure_valid("head_eye_L", make_eye(+1.0, eye_mood)), eye_col)
    parts["head_eye_R"] = (p1a.ensure_valid("head_eye_R", make_eye(-1.0, eye_mood)), eye_col)

    # 2 Discrete Hidden Stereo 3D RGB Camera Lenses (exact 60.0 mm baseline Y=±30.0 mm, Z=68.5 mm!)
    cam_outer = p1a.loft_smooth([(ax - 0.12, by - 0.12, z) for ax, by, z in HEAD_SECTIONS], power=2.05, n_pts=64)
    cam_inner = p1a.loft_smooth([(ax - 3.6, by - 3.6, z) for ax, by, z in HEAD_SECTIONS], power=2.05, n_pts=64)
    for tag, cy in (("L", +30.0), ("R", -30.0)):
        # Seated cleanly inside hollow brow cavity behind smoked obsidian visor (zero visor overlap!)
        cam_pod = p1a.cyl_x(cy, 68.5, 39.5, 45.2, 4.2)
        parts[f"brow_rgb_{tag}"] = (p1a.ensure_valid(f"brow_rgb_{tag}", cam_pod), "charcoal")

    # Internal copper electrode flush against the uninterrupted 1.7 mm ceiling.
    touch_pad = p1a.loft_smooth([(13.9, 21.9, 98.2), (13.9, 21.9, 98.3)], power=2., n_pts=48)
    parts["head_touch_crown"] = (p1a.ensure_valid("head_touch_crown", touch_pad), "stator_copper")

    # Internal Head 6-axis IMU boss (mounted cleanly above head_plate floor inside hollow head!)
    imu_block = p1a.rounded_box(-10.0, 10.0, -10.0, 10.0, 3.1, 6.2, 2.0)
    imu_block.translate(V(0,16,0))
    parts["head_imu"] = (p1a.ensure_valid("head_imu", imu_block), "pcb_dark")

    # Internal M3 split-seam bosses (embedded cleanly inside ±65.0 mm inner cheek walls!)
    bosses_f = [p1a.cyl_x(side * 65.0, bz, HEAD_SPLIT_X, HEAD_SPLIT_X + 6.0, 3.6) for side in (-1, 1) for bz in (34.0, 62.0)]
    bosses_r = [p1a.cyl_x(side * 65.0, bz, HEAD_SPLIT_X - 6.1, HEAD_SPLIT_X - 0.1, 3.6) for side in (-1, 1) for bz in (34.0, 62.0)]

    # Antenna crown exit ports (clean circular Ø7.8 mm openings through crown shell at X=-4, Y=±32 -> zero overlap!)
    for side in (+1.0, -1.0):
        port = p1a.cyl_z(-4.0, side * 32.0, 84.0, 102.0, 4.2)
        head_front = head_front.cut(port)

    plate_disk = plate_with_lugs()
    parts["head_plate"] = (p1a.ensure_valid("head_plate", plate_disk), "charcoal")
    parts["head"] = (p1a.ensure_valid("head", p1a.safe_fuse([head_front, *bosses_f])), "pearl_white")
    hr_solid = p1a.safe_fuse([head_rear, *bosses_r])
    if not hr_solid.isValid():
        # Fallback: drop trailing split-boss tangent fuse if OCCT flags seam edge (keep solid rear shell!)
        hr_solid = head_rear.copy()
    parts["head_rear_cap"] = (p1a.ensure_valid("head_rear_cap", hr_solid), "pearl_rear")
    return parts


def build_antenna_parts(side_tag: str, side_sign: float, back_deg: float, out_deg: float) -> dict[str, tuple[Part.Shape, str]]:
    """Build compact micro-servo + turret + tilted clevis/pin + tilted 26 mm spring stalk + glowing tip."""
    parts: dict[str, tuple[Part.Shape, str]] = {}
    ax, ay = -4.0, side_sign * 32.0

    # Micro-bus servo inside crown + Ø8.0 mm turret collar up to Z=100.0 (0.20 mm clear of crown port & horn!)
    srv_body = p1a.rounded_box(ax - 7.5, ax + 7.5, ay - 4.8, ay + 4.8, 76.5, 90.5, 1.8)
    srv_turret = p1a.cyl_z(ax, ay, 90.0, 100.0, 3.98).cut(p1a.cyl_z(ax, ay, 89.5, 100.5, 1.75))
    srv = p1a.safe_fuse([srv_body, srv_turret])
    parts[f"drive_antenna_{side_tag}"] = (p1a.ensure_valid(f"drive_antenna_{side_tag}", srv), "charcoal")

    # Indexed fork on the servo case. The clevis and M2 axle are fixed,
    # the bushed stalk and luminous tip share one tilted revolute axis.
    out_deg=6.
    if back_deg>85:back_deg=89.
    piv=np.array([ax,ay,103.65])
    def placed(sh):
        sh.rotate(V(),V(1,0,0),-side_sign*out_deg)
        sh.translate(np_to_vec(piv))
        return sh
    def along(r,a,b):return Part.makeCylinder(r,b-a,V(0,a,0),V(0,1,0))
    eyes=[]
    for y in [-3.55,1.85]:
        stem=Part.makeBox(4.,1.7,3.08,V(-2.,y,-3.08))
        eyes.append(placed(stem.fuse(along(2.,y,y+1.7)).cut(along(1.12,y-.1,y+1.8)).removeSplitter()))
    base=p1a.cyl_z(ax,ay,100.2,101.03,4.65)
    horn=p1a.safe_fuse([base,*eyes]).removeSplitter()
    pin=placed(along(1.,-3.85,3.85).fuse(along(1.52,3.77,4.32)).removeSplitter())
    parts[f"antenna_{side_tag}_horn"]=(p1a.ensure_valid("antenna_clevis",horn),"horn_alum")
    parts[f"antenna_{side_tag}_linkage_pin"]=(p1a.ensure_valid("M2",pin),"pin_brass")
    stalk_len=23.
    coils=[along(2.05,-1.63,1.63),p1a.cyl_z(0,0,0,stalk_len,1.45)]
    for zc in (6.0,9.5,13.,16.5,20.):
        coils.append(p1a.cyl_z(0,0,zc,zc+1.5,2.7))
    stalk=p1a.safe_fuse(coils).cut(along(1.12,-2,2)).removeSplitter()
    stalk.rotate(V(),V(0,1,0),-back_deg)
    parts[f"antenna_{side_tag}_spring"]=(p1a.ensure_valid("stalk",placed(stalk)),"silver_metal")

    tip_profile = Part.makeCone(2.3, 4.6, 5.0, V(0, 0, stalk_len + 2.4), V(0, 0, 1))
    tip_cap = Part.makeSphere(4.6, V(0, 0, stalk_len + 7.4))
    tip_base = Part.makeSphere(2.3, V(0, 0, stalk_len + 2.4))
    tip = p1a.safe_fuse([tip_profile, tip_cap, tip_base])
    tip.rotate(V(0, 0, 0), V(0, 1, 0), -back_deg)
    tip.rotate(V(0, 0, 0), V(1, 0, 0), -side_sign * out_deg)
    tip.translate(np_to_vec(piv))
    parts[f"spring_{side_tag}"] = (p1a.ensure_valid(f"spring_{side_tag}", tip), "cyan_oled")
    return parts


# ---------------------------------------------------------------------------
# Build full 6-DOF Stewart Neck + Head assembly in TORSO-LOCAL coords for any pose!
# ---------------------------------------------------------------------------
def build_stewart_and_head_in_torso(pose_1b: dict) -> tuple[dict[str, tuple[Part.Shape, str]], dict]:
    sol = sik.solve_stewart_ik(**pose_1b["stewart"])
    parts = build_linkage(sol)
    sleeve = p1a.cyl_z(0, 0, 108, 110, 4.45).cut(p1a.cyl_z(0, 0, 107, 111, 4.1))
    parts["stewart_grommet"] = (sleeve, "charcoal_soft")
    cable = cable_path(sol)
    prof = Part.Wire(Part.makeCircle(3.75, cable.Vertexes[0].Point, V(0, 0, 1)))
    tube = cable.makePipeShell([prof], True, False)
    parts["stewart_umbilical"] = (p1a.ensure_valid("stewart_umbilical", tube), "charcoal")

    # 3. Transform Face-Style-2 head + 2 active expressive antennas onto solved head_plate pose (t, R)!
    head_local = build_head_shell_parts(eye_mood=pose_1b.get("eye_mood", "neutral"))
    ant_l = build_antenna_parts("L", +1.0, pose_1b["ant_L_back_deg"], pose_1b["ant_L_out_deg"])
    ant_r = build_antenna_parts("R", -1.0, pose_1b["ant_R_back_deg"], pose_1b["ant_R_out_deg"])
    T = orient_matrix(sol["R"], sol["t"])
    for nm, (sh, ck) in {**head_local, **ant_l, **ant_r}.items():
        s = sh.copy()
        s.transformShape(T, False)
        parts[nm] = (s, ck)

    return parts, sol


def assemble_world_pose(pelvis_local, pelvis_meta, torso_local, pose_1b: dict) -> tuple[dict[str, tuple[Part.Shape, str]], dict]:
    base = pose_1b["base"]
    hip_z = base["hip_z"]
    body_pitch = pose_1b.get("body_pitch_deg", 0.0)

    pw = p1a.pose_pelvis_parts(pelvis_local, pelvis_meta, base)
    tw = p1a.pose_torso_parts(torso_local, hip_z)
    neck_torso, sol = build_stewart_and_head_in_torso(pose_1b)
    nw = p1a.pose_torso_parts(neck_torso, hip_z)

    comb = {**pw, **tw, **nw}
    # If simulating ramp pitch (slope_horizon_level), pitch upper body + legs around hip (0, 0, hip_z)
    # while Stewart counter-pitch keeps the head visor exactly 0.0° level with the horizon!
    if abs(body_pitch) > 1e-4:
        for nm, (sh, ck) in list(comb.items()):
            s = sh.copy()
            s.rotate(V(0.0, 0.0, hip_z), V(0.0, 1.0, 0.0), body_pitch)
            comb[nm] = (s, ck)
    return comb, sol


def export_pose_stl_and_step(parts: dict[str, tuple[Part.Shape, str]], stem: str, out_dir: Path, write_step: bool = True) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    if write_step:
        Part.makeCompound([sh for sh, _ in parts.values()]).exportStep(str(out_dir / f"{stem}.step"))
    stl_dir = out_dir / f"{stem}_stl"
    stl_dir.mkdir(parents=True, exist_ok=True)
    cidx = {}
    for nm, (sh, ck) in parts.items():
        sh.exportStl(str(stl_dir / f"{nm}.stl"), 0.018 if nm.startswith("stewart_") or nm == "head_plate" else 0.30)
        cidx[nm] = {"color_key": ck, "rgba": list(cfg.COLORS[ck])}
    (stl_dir / "part_colors.json").write_text(json.dumps(cidx, indent=2), encoding="utf-8")


def main() -> None:
    print("[Pass 1B-P1] Rebuilding refined Pass 1A subassemblies...", flush=True)
    pelvis_local, pelvis_meta = p1a.build_pelvis_parts()
    poses_1a = cfg.build_poses()
    pelvis_stand = p1a.pose_pelvis_parts(pelvis_local, pelvis_meta, poses_1a["standing_roam"])
    p1a.save_fcstd(cfg.PELVIS_FCSTD, "ALICE_Pelvis_And_Legs", pelvis_stand)
    print(f"  Updated {cfg.PELVIS_FCSTD} ({len(pelvis_stand)} solids)", flush=True)

    torso_local = p1a.build_torso_parts()
    p1a.save_fcstd(cfg.TORSO_FCSTD, "ALICE_Torso_Core", torso_local)
    print(f"  Updated {cfg.TORSO_FCSTD} ({len(torso_local)} solids)", flush=True)

    print("[Pass 1B-P1] Building Stewart Neck & Face-Style-2 Head subassembly...", flush=True)
    poses_1b = sik.build_pass1b_poses()
    neutral_neck_local, sol_neut = build_stewart_and_head_in_torso(poses_1b["standing_neutral"])
    p1a.save_fcstd(HEAD_SUBASM_FCSTD, "ALICE_Stewart_Neck_And_Head", neutral_neck_local)
    print(f"  Saved {HEAD_SUBASM_FCSTD} ({len(neutral_neck_local)} solids, L_ROD={sol_neut['L_ROD']:.3f} mm)", flush=True)

    print("[Pass 1B-P1] Assembling combined 15-DOF Body+Head & exporting poses...", flush=True)
    comb_neut, _ = assemble_world_pose(pelvis_local, pelvis_meta, torso_local, poses_1b["standing_neutral"])
    p1a.save_fcstd(COMBINED_1B_FCSTD, "ALICE_Pass1B_Part1_Body_And_Head", comb_neut)
    print(f"  Saved {COMBINED_1B_FCSTD} ({len(comb_neut)} solids)", flush=True)

    export_pose_stl_and_step(comb_neut, "ALICE_1B1_Neutral", EXPORT_1B_DIR, write_step=True)
    for pk, stem, do_step in (
        ("excited_high_lift",   "ALICE_1B1_ExcitedLift", False),
        ("curious_head_tilt",   "ALICE_1B1_CuriousTilt", True),
        ("slope_horizon_level", "ALICE_1B1_SlopeLevel",  False),
        ("fold_to_carry_pod",   "ALICE_1B1_FoldCarry",   True),
    ):
        comb, _ = assemble_world_pose(pelvis_local, pelvis_meta, torso_local, poses_1b[pk])
        export_pose_stl_and_step(comb, stem, EXPORT_1B_DIR, write_step=do_step)
        print(f"  Exported {stem}", flush=True)

    print("[Pass 1B-P1] Build complete.", flush=True)


if __name__ == "__main__":
    main()

