"""Generate ALICE SI models and exercise two unrestrained 200-tick holds.

Run with the Studio Python interpreter, -B. All CAD inputs are in the standing
world frame (mm); all exported joint displacements are relative to this pose.
MJCF uses six actuated cranks and six closed linkages. URDF, a tree format,
uses the equivalent platform XYZ + yaw/pitch/roll coordinates.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from alice_paths import build_env

os.environ.update(build_env())
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import mujoco as mj
import numpy as np
import trimesh
import pass1a_config as cfg
import stewart_ik as ik

REPORTS = ROOT / "cad/exports/gate1_final"
SIM = ROOT / "simulation"
MJCF = ROOT / "rl_training/alice_23dof.xml"
URDF = SIM / "alice_23dof.urdf"
ASSETS = SIM / "alice_meshes"
BASE = cfg.build_poses()
STAND = BASE["standing_roam"]
HIP_Z = STAND["hip_z"]
TORSO_Z = HIP_Z + cfg.TORSO_Z_BASE
Z_OFFSET = np.array([0., 0., TORSO_Z])
SOLUTION = ik.solve_stewart_ik()
PIVOT = (cfg.KICK_PIVOT_X, 0, HIP_Z+cfg.KICK_PIVOT_Z)
NEUTRAL = "standing_neutral"
PARK = "parked_0w_kickstand"
for side in 'LR':
    BASE[PARK]['q_hip_'+side],BASE[PARK]['q_knee_'+side]=cfg.solve_leg_ik(-56,-95)
KICK_DELTA = math.radians(BASE[PARK]["q_kick"]-cfg.kickstand_retract_angle_deg())
STS_TORQUE = 30 * 0.0980665   # 30 kgf cm, an upper bound, not continuous torque
MM = .001
Y = (0., 1., 0.)
X = (1., 0., 0.)
Z = (0., 0., 1.)


def read(path):
    return path.read_text(encoding="utf-8")


def num(v):
    return f"{float(v):.14g}"


def vec(v):
    return " ".join(map(num, v))


def write_xml(root, path):
    ET.indent(root, "  ")
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


@dataclass
class Joint:
    name: str
    parent: str
    child: str
    origin: np.ndarray
    axis: np.ndarray
    kind: str
    limits: tuple | None
    effort: float
    kp: float
    kd: float
    damping: float
    armature: float
    mimic: str | None = None
    multiplier: float = 1.0


def joint(name, parent, child, xyz_mm, axis, kind="hinge", limits=(-2.8, 2.8),
          effort=STS_TORQUE, kp=95., kd=1.5, damping=.035, armature=.002,
          mimic=None, multiplier=1.):
    unit = np.asarray(axis, float)
    if abs(np.linalg.norm(unit)-1) > 1e-5:
        raise ValueError(f"{name} must have a unit axis")
    return Joint(name, parent, child, np.array(xyz_mm)*MM, unit, kind,
                 limits, effort, kp, kd, damping, armature, mimic, multiplier)


def kinematics(arms, parallel):
    """Order parents before their children. All frames use neutral world axes."""
    joints = [joint("torso_mount", "pelvis", "torso", Z_OFFSET, Z, "fixed")]
    for side, sign in (("L", 1), ("R", -1)):
        hip, knee = STAND["q_hip_"+side], STAND["q_knee_"+side]
        (xk, zk), (xw, zw) = cfg.forward_leg_fk(hip, knee)
        thigh, shank = "thigh_"+side, "shank_"+side
        joints.extend([
            joint("hip_pitch_"+side, "pelvis", thigh, [0, sign*72.5, HIP_Z], Y,
                  limits=(-2.8, 1.95), kp=260., kd=5., armature=.005),
            joint("knee_pitch_"+side, thigh, shank, [xk, sign*82., zk+HIP_Z], Y,
                  limits=(-1.32, 1.86), kp=260., kd=4., armature=.004),
            joint("wheel_"+side, shank, "wheel_"+side+"_body",
                  [xw, sign*cfg.WHEEL_CENTER_Y, zw+HIP_Z], Y,
                  limits=None, effort=1.5, kp=0., kd=.035, armature=.0004),
        ])
    joints.append(joint("kickstand_pitch", "pelvis", "parking_stand", PIVOT, Y,
                        limits=(KICK_DELTA-.01, .01)))
    for name, f in arms["joints"].items():
        p = f["type"] if "type" in f else ("prismatic" if "grip" in name else "hinge")
        if p == "prismatic":
            j = joint(name, f["parent"], f["child"], f["origin_mm"], f["axis"],
                      "slide", f["range"], effort=20, kp=1200, kd=5., damping=.5,
                      armature=.002, mimic=f.get("mimic"), multiplier=f.get("multiplier", 1.))
        else:
            j = joint(name, f["parent"], f["child"], f["origin_mm"], f["axis"],
                      limits=f.get("range", (-2.8, 2.8)))
        joints.append(j)
    platform = Z_OFFSET + SOLUTION["t"]
    for i in range(6):
            name = f"stewart_{i+1}"
            axis = ik.HORN_TANGENT_SIGN[i]*ik.U_AXIS[i]
            joints.append(joint(name, "torso", name+"_crank", Z_OFFSET+SOLUTION["S"][i], axis,
                                limits=np.deg2rad([-71., 79.]), effort=.4, kp=14, kd=.18,
                                damping=.01, armature=.00025))
            if parallel:
                joints.append(joint(name+"_spherical", name+"_crank", name+"_rod",
                                    Z_OFFSET+SOLUTION["B"][i], Z, kind="ball"))
            else:
                link=name+"_crank"
                for end,axis in [('yaw',Z),('pitch',Y),('roll',X)]:
                    out=name+("_rod" if end=="roll" else "_socket_"+end)
                    joints.append(joint(name+"_ball_"+end,link,out,Z_OFFSET+SOLUTION["B"][i],
                                        axis,limits=None,effort=0.,damping=0.,armature=0.))
                    link=out
    if parallel:
        joints.append(joint("platform", "torso", "head_plate", platform, Z, kind="platform"))
    else:
        parent = "torso"
        for name, axis, bound in (("surge", X, .012), ("sway", Y, .012), ("heave", Z, .018),
                                  ("yaw", Z, .40), ("pitch", Y, .22), ("roll", X, .33)):
            child = "head_plate" if name == "roll" else "platform_"+name
            joints.append(joint("head_"+name, parent, child, platform, axis,
                                "slide" if bound < .1 else "hinge", (-bound, bound),
                                effort=16. if bound < .1 else .4))
            parent = child
    for side, sign in (("L", 1), ("R", -1)):
        joints.append(joint("antenna_"+side, "head_plate", "spring_"+side,
                            platform+[-4., sign*32., 103.65], (0., -math.cos(math.radians(6)), sign*math.sin(math.radians(6))),
                            limits=(-.4, 1.3), effort=.18, kp=1.5, kd=.015, damping=.001,
                            armature=.00002))
    return joints


def part_owner(name, arms, parallel):
    if name.startswith('loom_hip_'):return 'pelvis'
    if name.startswith('loom_arm_'):return 'upper_arm_'+name[-1]
    if name in arms["part_links"]:
        return arms["part_links"][name]
    for side in ("L", "R"):
        if name.startswith(("hip_pitch_"+side, "drive_knee_pitch_"+side,
                            f"knee_pitch_{side}_servo_cowl", f"knee_pitch_{side}_idler_bearing", "thigh_"+side)):
            return "thigh_"+side
        if name.startswith(("knee_pitch_"+side, "shank_"+side, f"wheel_{side}_fender", "drive_wheel_"+side)):
            return "shank_"+side
        if name.startswith("wheel_"+side+"_"):
            return "wheel_"+side+"_body"
        if name in (f"antenna_{side}_horn", f"antenna_{side}_linkage_pin"):
            return "head_plate"
        if name.startswith(("antenna_"+side, "spring_"+side)):
            return "spring_"+side
    if name.startswith(("parking_stand", "kickstand_")):
        return "parking_stand"
    if name.startswith(("pelvis", "battery", "cliff_", "drive_hip_", "drive_kickstand")):
        return "pelvis"
    if name.startswith(("drive_antenna_", "head", "brow_rgb_")):
        return "head_plate"
    if name.startswith("stewart_") and name.split("_")[1].isdigit():
        leg = "_".join(name.split("_")[:2])
        if name.endswith(("_upper_stud", "_ball_head", "_nut_head")):
            return "head_plate"
        return leg+("_rod" if name.endswith("_tie_rod") else "_crank")
    if name.startswith(("torso", "carry_", "mic_", "waist_", "drive_stewart_", "stewart_")):
        return "torso"
    raise KeyError("Unassigned part "+name)


def aggregate(parts):
    mass = sum(p["mass_kg"] for p in parts)
    if not np.isfinite(mass) or mass <= 0:
        raise ValueError("Invalid link mass")
    center = sum(p["mass_kg"]*np.asarray(p["com_mm"])*MM for p in parts)/mass
    inertia = np.zeros((3, 3))
    for p in parts:
        r = np.asarray(p["com_mm"])*MM-center
        inertia += (np.array(p["inertia_kg_m2"])+
                    p["mass_kg"]*((r@r)*np.eye(3)-np.outer(r, r)))
    eigen = np.linalg.eigvalsh(inertia)
    if eigen[0] <= 0 or eigen[2] > eigen[:2].sum()+1e-12:
        raise ValueError(f"Nonphysical inertia {eigen}")
    return mass, center, inertia


def convert_meshes(folder, colors):
    """Recenter the CAD triangles and convert ASCII millimeter STL to binary SI STL."""
    ASSETS.mkdir(parents=True, exist_ok=True)
    centers = {}
    for name in colors:
        src = folder / (name+".stl")
        mesh = trimesh.load_mesh(src, process=False)
        center = mesh.bounds.mean(axis=0)
        if not np.isfinite(center).all() or len(mesh.faces) < 4:
            raise ValueError(str(src))
        mesh.vertices = (mesh.vertices-center)*MM
        mesh.export(ASSETS / src.name, file_type="stl")
        centers[name] = center*MM
    return centers


def contacts(links):
    # Contact primitives approximate the actual wheel treads and two stand
    # pads. Remaining geometry is visual, not used for self-collision.
    for side in ("L", "R"):
        yield "wheel_"+side+"_body", "cylinder", [cfg.R_WHEEL*MM, cfg.WHEEL_W*MM/2], [0,0,0], -math.pi/2
    for sign in (-1, 1):
        # Neutral kickstand is rotated 90 degrees about Y. Use sphere pads
        # centered at the nominal contact patch, offset up by the radius.
        off = np.array([-cfg.KICK_LEG_LEN, sign*28., -cfg.KICK_DOGLEG_X])*MM
        off += np.array([-math.sin(KICK_DELTA), 0., math.cos(KICK_DELTA)])*.004
        yield "parking_stand", "sphere", [.004], off, 0.
    yield "pelvis", "box", [.088,.042,.034], [0,0,0], 0.
    yield "torso", "sphere", [.066], [0,0,.065], 0.
    yield "head_plate", "sphere", [.05], [0,0,.05], 0.
    # Preserve the original contact indices. Use separate cheeks and tangent
    # strips so the wheel well and the concave guard remain open.
    a,b,c,d=cfg.FORK_STACK
    inner,outer=cfg.GUARD_RADII
    edges=np.radians(np.linspace(*cfg.GUARD_ANGLES,13))
    for side,sign in [('L',1),('R',-1)]:
        body='shank_'+side
        tilt=math.radians(STAND['q_hip_'+side]+STAND['q_knee_'+side])
        def offset(z,y):
            return np.array([z*math.sin(tilt),sign*(y-82.),z*math.cos(tilt)])*MM
        for lo,hi in [(a,b),(c,d)]:
            yield body,'box',np.array([22,(hi-lo)/2,47.5])*MM,offset(-87.5,(lo+hi)/2),(0,tilt,0)
        yield body,'box',np.array([24,(d-a)/2,31.5])*MM,offset(-8.5,(a+d)/2),(0,tilt,0)
        for start,end in zip(edges,edges[1:]):
            t=(start+end)/2
            center=offset(-cfg.L_TIBIA,(b+c)/2)+np.array([math.sin(t),0,math.cos(t)])*(inner+outer)*MM/2
            size=np.array([outer*math.tan((end-start)/2),(c-b)/2,(outer-inner)/2])*MM
            yield body,'box',size,center,(0,t,0)


def contact_rpy(angle):
    return vec(angle if isinstance(angle,tuple) else (angle,0,0))


def bodies(joints, parts, arms, parallel):
    origins = {"pelvis": np.array([0., 0., HIP_Z*MM])}
    parent_joint = {}
    for j in joints:
        if j.parent not in origins or j.child in origins:
            raise ValueError(j)
        origins[j.child] = j.origin
        parent_joint[j.child] = j
    by_link = {name: [] for name in origins}
    for key in parts:
        by_link[part_owner(key, arms, parallel)].append(key)
    return origins, parent_joint, by_link


def tensor6(t):
    return t[0, 0], t[1, 1], t[2, 2], t[0, 1], t[0, 2], t[1, 2]


def make_urdf(parts, arms, colors, centers):
    joints = kinematics(arms, False)
    origins, _, groups = bodies(joints, parts, arms, False)
    root = ET.Element("robot", name="ALICE_23DOF")
    root.append(ET.Comment("SI units, neutral relative. The 6 head coordinates are dependent platform outputs. The 6 crank branches terminate at free rod ends. Three passive revolutes represent each ball. Closed loops in SDF and MJCF."))
    links = {}
    for link, xyz in origins.items():
        body = links[link] = ET.SubElement(root, "link", name=link)
        if not groups[link] and (link.startswith("platform_") or "_socket_" in link):
            continue  # massless virtual coordinates for URDF's single-axis joints
        mass, center, t = aggregate([parts[k] for k in groups[link]])
        inertial = ET.SubElement(body, "inertial")
        ET.SubElement(inertial, "origin", xyz=vec(center-xyz))
        ET.SubElement(inertial, "mass", value=num(mass))
        ET.SubElement(inertial, "inertia", **dict(zip(("ixx","iyy","izz","ixy","ixz","iyz"), map(num, tensor6(t)))))
        for k in groups[link]:
            if k not in colors:
                continue
            v = ET.SubElement(body, "visual", name=k)
            ET.SubElement(v, "origin", xyz=vec(centers[k]-xyz))
            ET.SubElement(ET.SubElement(v, "geometry"), "mesh", filename=f"alice_meshes/{k}.stl")
            ET.SubElement(ET.SubElement(v, "material", name="mat_"+k), "color", rgba=vec(colors[k]["rgba"]))
    for body, shape, size, pos, angle in contacts(links):
        c = ET.SubElement(links[body], "collision")
        ET.SubElement(c, "origin", xyz=vec(pos), rpy=contact_rpy(angle))
        g = ET.SubElement(c, "geometry")
        if shape == "box":
            ET.SubElement(g, shape, size=vec(2*np.array(size)))
        elif shape == "sphere":
            ET.SubElement(g, shape, radius=num(size[0]))
        else:
            ET.SubElement(g, shape, radius=num(size[0]), length=num(2*size[1]))
    for j in joints:
        kind = {"hinge": "revolute" if j.limits is not None else "continuous",
                "fixed":"fixed", "slide":"prismatic"}[j.kind]
        node = ET.SubElement(root, "joint", name=j.name, type=kind)
        ET.SubElement(node, "parent", link=j.parent)
        ET.SubElement(node, "child", link=j.child)
        ET.SubElement(node, "origin", xyz=vec(j.origin-origins[j.parent]))
        if j.kind == "fixed":
            continue
        ET.SubElement(node, "axis", xyz=vec(j.axis))
        limits = ET.SubElement(node, "limit", effort=num(j.effort), velocity="0.1" if j.kind == "slide" else "6")
        if j.limits is not None:
            limits.set("lower",num(j.limits[0]))
            limits.set("upper",num(j.limits[1]))
        ET.SubElement(node, "dynamics", damping=num(j.damping))
        if j.mimic:
            ET.SubElement(node, "mimic", joint=j.mimic, multiplier=num(j.multiplier), offset="0")
    write_xml(root, URDF)


def key_poses(model):
    park = model.qpos0.copy()
    park[2] = BASE[PARK]["hip_z"]*MM
    for side in ("L", "R"):
        for label in ("hip", "knee"):
            key = f"q_{label}_{side}"
            addr = model.joint(f"{label}_pitch_{side}").qposadr[0]
            park[addr] = math.radians(BASE[PARK][key]-STAND[key])
    park[model.joint("kickstand_pitch").qposadr[0]] = KICK_DELTA
    return {NEUTRAL: model.qpos0.copy(), PARK: park}


def make_mjcf(parts, arms, colors, centers):
    joints = kinematics(arms, True)
    origins, parent_joint, groups = bodies(joints, parts, arms, True)
    root = ET.Element("mujoco", model="ALICE_23DOF")
    root.append(ET.Comment("All driven coordinates are neutral-relative SI. Enable park_latch only in the deployed parked configuration."))
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false",
                  meshdir="../simulation/alice_meshes", autolimits="true")
    ET.SubElement(root, "option", timestep=".002", gravity="0 0 -9.81", integrator="implicitfast",
                  solver="Newton", iterations="60", tolerance="1e-10", cone="elliptic")
    assets = ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "geom", name="floor", type="plane", size="1.5 1.5 .02",
                  rgba=".8 .84 .88 1", contype="1", conaffinity="2")
    ET.SubElement(world, "light", pos=".8 -.6 1.6", dir="-.6 .5 -1")
    eq = ET.SubElement(root, "equality")
    motor = ET.SubElement(root, "actuator")
    links = {}
    drives = {}
    for link, xyz in origins.items():
        j = parent_joint.get(link)
        parent = links[j.parent] if j else world
        links[link] = body = ET.SubElement(parent, "body", name=link,
                                           pos=vec(xyz-origins[j.parent] if j else xyz))
        if not j:
            ET.SubElement(body, "freejoint", name="floating_base")
        elif j.kind == "platform":
            # Six passive coordinates relative to torso, constrained by the
            # upper spherical anchors of all six independently driven legs.
            for axis, name in zip((X,Y,Z), ("x","y","z")):
                ET.SubElement(body, "joint", name="passive_head_"+name, type="slide",
                              axis=vec(axis), damping=".5")
            ET.SubElement(body, "joint", name="passive_head_rotation", type="ball", damping=".002")
        elif j.kind == "ball":
            ET.SubElement(body, "joint", name=j.name, type="ball", damping=".00003")
            i = int(j.name.split("_")[1])-1
            anchor = Z_OFFSET+SOLUTION["P"][i]
            ET.SubElement(eq, "connect", name=f"ball_head_{i+1}", body1=link, body2="head_plate",
                          anchor=vec(anchor*MM-xyz), solref=".004 1", solimp=".99 .999 .0001")
        elif j.kind != "fixed":
            node = ET.SubElement(body, "joint", name=j.name, type=j.kind, axis=vec(j.axis),
                                 damping=num(j.damping), armature=num(j.armature))
            if j.limits is not None:
                node.set("range",vec(j.limits))
            if j.mimic:
                ET.SubElement(eq,"joint", name=j.name+"_coupling", joint1=j.name, joint2=j.mimic,
                              polycoef=vec((0.,j.multiplier,0.,0.,0.)), solref=".004 1")
            else:
                drives[j.name] = j
                effort = vec((-j.effort,j.effort))
                ET.SubElement(motor, "motor", name="drive_"+j.name, joint=j.name, gear="1",
                              ctrlrange=effort, forcerange=effort)
        mass, center, t = aggregate([parts[k] for k in groups[link]])
        ET.SubElement(body, "inertial", pos=vec(center-xyz), mass=num(mass), fullinertia=vec(tensor6(t)))
        for k in groups[link]:
            if k not in colors:
                continue
            ET.SubElement(assets, "mesh", name=k, file=k+".stl", inertia="shell")
            ET.SubElement(body, "geom", name=k, type="mesh", mesh=k, pos=vec(centers[k]-xyz),
                          rgba=vec(colors[k]["rgba"]), contype="0", conaffinity="0", group="1")
    for i, (link, shape, size, pos, angle) in enumerate(contacts(links)):
        ET.SubElement(links[link], "geom", name=f"contact_{link}_{i}", type=shape,
                      euler=contact_rpy(angle), size=vec(size), pos=vec(pos), friction="1.1 .002 .001",
                      solref=".008 1", solimp=".98 .999 .0001", rgba="0 0 0 0", group="3",
                      contype="2", conaffinity="1")
    ET.SubElement(eq, "joint", name="park_latch", joint1="kickstand_pitch", active="false",
                  polycoef=vec([KICK_DELTA, 0.,0.,0.,0.]), solref=".004 1", solimp=".99 .999 .001")
    write_xml(root, MJCF)
    model = mj.MjModel.from_xml_path(str(MJCF))
    keys = ET.SubElement(root, "keyframe")
    for name,q in key_poses(model).items():
        ET.SubElement(keys, "key", name=name, qpos=vec(q))
    write_xml(root, MJCF)
    return drives


def support_feedforward(m, d, parked):
    """Projected static reactions at the wheel axles and parked foot center."""
    load = mj.mj_getTotalmass(m)*9.81
    ax = d.body("wheel_L_body").xpos[0]
    stand = d.geom("contact_parking_stand_2").xpos
    foot_share = np.clip((d.subtree_com[1,0]-ax)/(stand[0]-ax),0,1) if parked else 0.
    ff = d.qfrc_bias.copy()
    jac = np.zeros((3, m.nv))
    for name in ("wheel_L_body", "wheel_R_body"):
        mj.mj_jacBody(m,d,jac,None,m.body(name).id)
        ff -= .5*load*(1-foot_share)*jac[2]
    if parked:
        mj.mj_jac(m,d,jac,None,stand,m.body("parking_stand").id)
        ff -= load*foot_share*jac[2]
    return ff


def hold(m, drives, pose):
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key(pose).id)
    parked = pose == PARK
    d.eq_active[m.equality("park_latch").id] = parked
    mj.mj_forward(m,d)
    start = d.qpos.copy()
    tip = d.body("head_plate").xpos.copy()
    peak = tilt = drop = closure = kick = jaw_skew = 0.
    support = set()
    peak_contact = penetration = 0.
    wrench = np.zeros(6)
    for step in range(200):
        ff = support_feedforward(m,d,parked)
        # Wheel torque balances the inverted pendulum by rolling toward the
        # projected CoM. The floating root is never commanded or constrained.
        axles = (d.body("wheel_L_body").xpos[0]+d.body("wheel_R_body").xpos[0])/2
        error = d.subtree_com[1,0]-axles
        for name, j in drives.items():
            index = m.joint(name).dofadr[0]
            qindex = m.joint(name).qposadr[0]
            u = ff[index]+j.kp*(start[qindex]-d.qpos[qindex])-j.kd*d.qvel[index]
            if name.startswith("wheel_") and not parked:
                u += 18*error+.22*d.qvel[4]
            if name == "kickstand_pitch" and parked:
                u = 0.
            d.ctrl[m.actuator("drive_"+name).id] = np.clip(u,-j.effort,j.effort)
        mj.mj_step(m,d)
        if not all(np.isfinite(a).all() for a in (d.qpos,d.qvel,d.qacc,d.ctrl)):
            raise ArithmeticError(f"{pose} nonfinite state at tick {step+1}")
        peak = max(peak, np.max(abs(d.qvel)))
        tilt = max(tilt, math.degrees(math.acos(np.clip(d.xmat[1,8],-1,1))))
        drop = max(drop, start[2]-d.qpos[2])
        kick = max(kick, abs(d.actuator("drive_kickstand_pitch").force[0]))
        for i in range(6):
            endpoint = d.body(f"stewart_{i+1}_rod")
            top = d.body("head_plate")
            a = endpoint.xpos + endpoint.xmat.reshape(3,3) @ ((SOLUTION["P"][i]-SOLUTION["B"][i])*MM)
            b = top.xpos + top.xmat.reshape(3,3) @ (ik.P_LOCAL[i]*MM)
            closure = max(closure, np.linalg.norm(a-b))
        for index,contact in enumerate(d.contact):
            mj.mj_contactForce(m,d,index,wrench)
            if not np.isfinite(wrench).all() or not math.isfinite(contact.dist):
                raise ArithmeticError('Nonfinite contact')
            peak_contact=max(peak_contact,float(np.linalg.norm(wrench[:3])))
            penetration=max(penetration,-contact.dist)
            support.update(m.body(m.geom_bodyid[g]).name for g in contact.geom if m.geom_bodyid[g])
        for j in m.jnt_qposadr:
            if not np.isfinite(d.qpos[j]):
                raise ArithmeticError("Invalid joint")
    warnings = {item.name: int(d.warning[item.value].number)
                for item in mj.mjtWarning.__members__.values() if item.value < len(d.warning)
                and d.warning[item.value].number}
    required = {"wheel_L_body","wheel_R_body"}
    if parked:
        required.add("parking_stand")
    ok = bool(not warnings and abs(d.time-200*m.opt.timestep)<1e-9 and peak<100 and
              tilt < 10 and drop < .020 and closure < .001 and required == support
              and peak_contact < 10*mj.mj_getTotalmass(m)*9.81 and penetration < .002
              and (not parked or kick == 0))
    return {"pose":pose, "ticks":200, "duration_s":float(d.time), "finite":True,
            "warnings":warnings, "peak_generalized_speed_SI":float(peak),
            "peak_contact_N":peak_contact,"peak_penetration_mm":penetration/MM,
            "max_tilt_deg":float(tilt), "max_pelvis_drop_mm":float(drop/MM),
            "max_stewart_closure_error_mm":float(closure/MM),
            "head_displacement_mm":float(np.linalg.norm(tip-d.body("head_plate").xpos)/MM),
            "peak_kickstand_motor_Nm":float(kick), "park_latch_engaged":parked,
            "ground_contacts":sorted(support), "passed":ok}


def run():
    data = json.loads(read(REPORTS/"mass_report.json"))
    arms = json.loads(read(REPORTS/"arm_frames.json"))
    parts = data["parts"]
    folder = REPORTS / "standing_neutral_stl"
    colors = json.loads(read(folder/"part_colors.json"))
    if colors.keys()-parts.keys():
        raise ValueError(f"Missing masses for {colors.keys()-parts.keys()}")
    tree = json.loads(read(ROOT/"docs/KINEMATIC_TREE.json"))
    centers = convert_meshes(folder, colors)
    make_urdf(parts, arms, colors, centers)
    drives = make_mjcf(parts, arms, colors, centers)
    from stewart_sdf import export
    export(MJCF,URDF)
    m = mj.MjModel.from_xml_path(str(MJCF))
    d = mj.MjData(m)
    mj.mj_forward(m,d)
    robot = ET.parse(URDF)
    frozen=json.loads(read(ROOT/'cad/leg_baseline.json'))['joints']
    for name,(origin,axis) in frozen.items():
        j=robot.find(f"./joint[@name='{name}']")
        if j.find('origin').get('xyz')!=origin or (not name.startswith('antenna_') and j.find('axis').get('xyz')!=axis):
            raise ValueError('Changed joint frame '+name)
    urdf_mass = sum(float(n.attrib["value"]) for n in robot.findall("./link/inertial/mass"))
    active={n.get('name') for n in robot.findall('joint') if n.get('type')!='fixed' and n.find('mimic') is None and not n.get('name').startswith('head_') and '_ball_' not in n.get('name')}
    assert active==set(drives)
    urdf_dofs=len(active)
    mass = float(mj.mj_getTotalmass(m))
    sdf_mass=sum(float(x.text) for x in ET.parse(URDF.with_suffix('.sdf')).findall('model/link/inertial/mass'))
    errors={name:abs(x-data['total_mass_kg'])*1000 for name,x in [('URDF',urdf_mass),('MJCF',mass),('SDF',sdf_mass)]}
    data['mass_gates']=dict(srs_budget_kg=5.5,budget_passed=data['total_mass_kg']<=5.5,maximum_engine_delta_g=.1,
        engine_deltas_g=errors,sync_passed=max(errors.values())<=.1)
    (REPORTS/'mass_report.json').write_text(json.dumps(data,indent=2,allow_nan=False),encoding='utf8')
    com_err = float(np.linalg.norm(d.subtree_com[1]/MM-data["com_mm"]))
    parity = (max(abs(x-data["total_mass_kg"]) for x in (mass, urdf_mass)) < 1e-9 and com_err<.001)
    requirements = {j["id"] for j in tree["joints"]}
    valid = (set(drives)==requirements and urdf_dofs==m.nu==23 and
             m.nmesh==len(robot.findall("./link/visual"))==len(colors))
    holds = [hold(m,drives,p) for p in (PARK,NEUTRAL)]
    report = {"mujoco":mj.__version__,"dt_s":float(m.opt.timestep),"nu":m.nu,
              "nq":m.nq,"nv":m.nv,"driven_joints":list(drives),"urdf_dofs":urdf_dofs,
              "closed_stewart_legs":6, "colored_mesh_count":m.nmesh,
              "mass_kg":mass,"urdf_mass_kg":urdf_mass,"bom_mass_kg":data["total_mass_kg"],
              "mass_parity":bool(parity),"neutral_com_error_mm":com_err,
              "mass_limit_ok":mass<=5.5,"estimated_parts":data.get("estimated_parts",[]),
              "models_valid":bool(valid),"tests":holds,"unchanged_frames":len(frozen)-2,"preserved_origins":len(frozen),"reindexed_axes":["antenna_L","antenna_R"],
              "fork_and_guard_geoms":sum(g.get('name','').startswith('contact_shank_')
                                         for g in ET.parse(MJCF).iter('geom')),
              "passed":bool(valid and parity and all(r["passed"] for r in holds)),
              "scope":["Free-base hold, gravity and rigid floor. No root weld or applied support force.",
                       "Joint PD, model bias and estimated support feed-forward. Parked stand uses an ideal passive latch.",
                       "Primitive ground contacts. Self-interference is tested in CAD, excluded here.",
                       "Closed Stewart rods in MJCF and SDF. URDF has six physical crank branches, passive rod joints and six dependent platform coordinates.",
                       "Umbilical visual follows the torso. Drive gains, armature, non-STS limits and friction are provisional.",
                       "Mass parity checks the input ledger independently of its part qualification or weight limit."]}
    (REPORTS/"physics_smoke.json").write_text(json.dumps(report,indent=2,allow_nan=False),encoding="utf-8")
    print(json.dumps({k:v for k,v in report.items() if k!="estimated_parts"},indent=2),flush=True)
    if not report["passed"]:
        raise SystemExit("Simulation audit failed")


if __name__ == "__main__":
    run()
