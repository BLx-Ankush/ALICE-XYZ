"""Headless ALICE plant, frozen robot with runtime task fixtures. SI units."""
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / 'rl_training/alice_23dof.xml'
WHEELS = [2, 5]
JAWS = [10, 14]
ARM_START = np.tile([2.37, 0., 1.65, .011], 2)
TOFS = ('FL', 'FR', 'RL', 'RR')
RAY_MASK = np.array([1, 0, 0, 0, 0, 0], np.uint8)
TERRAIN = ('flat', 'pit', 'stair', 'slope', 'curb', 'bump')


def arena(terrain, payload=False):
    """Keep every original inertial, constraint, joint and collision primitive."""
    if terrain not in TERRAIN:
        raise ValueError(terrain)
    root = ET.parse(SOURCE).getroot()
    assert root.find('compiler').get('inertiafromgeom') == 'false'
    world = root.find('worldbody')
    # Frozen visual geometry is non-colliding and contains ~70 MB of triangle data.
    mounts = {g.get('name'): np.fromstring(g.get('pos'), sep=' ')
              for b in world.iter('body') for g in b.findall("geom[@type='mesh']")}
    for body in world.iter('body'):
        for geom in body.findall("geom[@type='mesh']"):
            assert (geom.get('contype'), geom.get('conaffinity')) == ('0', '0')
            body.remove(geom)
    root.remove(root.find('asset'))
    world.remove(world.find("geom[@name='floor']"))

    def box(name, x, y, z, dx, dy, dz, tilt=0.):
        ET.SubElement(world, 'geom', name=name, type='box', pos=f'{x} {y} {z}',
                      size=f'{dx} {dy} {dz}', euler=f'{tilt} 0 0', group='0',
                      contype='1', conaffinity='6', friction='1.1 .002 .001')

    if terrain == 'pit':
        # ±220 mm to lips, 180 mm drop, 300 mm wide pits on either side.
        box('island', 0, 0, -.12, .22, 1., .12)
        box('lower', 0, 0, -.30, 3., 1., .12)
        for sign in (-1, 1):
            box('bank'+str(sign), sign*1.52, 0, -.12, 1., 1., .12)
    elif terrain == 'slope':
        box('banked', 0, 0, -.12/np.cos(.05), 3., 1., .12, .05)
    else:
        box('floor', 0, 0, -.12, 3., 1., .12)
        if terrain == 'curb':
            box('left_step', .56, .32, .009, .36, .32, .009)
        if terrain == 'stair':
            for i in range(3):
                h = .015 * (i+1)
                box('step'+str(i), .40+.4*i, 0, h/2, .2, 1., h/2)
        if terrain == 'bump':
            box('ridge', .19, 0, .004, .035, .7, .004)

    if payload:
        # Two sockets on a free 250 g carry bar. No welds or injected grasp forces.
        root.remove(root.find('keyframe'))
        bar = ET.SubElement(world, 'body', name='payload', pos='.3 0 .3')
        ET.SubElement(bar, 'freejoint', name='load_free')
        ET.SubElement(bar, 'inertial', pos='0 0 -.027', mass='.25',
                      diaginertia='.003 .00022 .00293')
        common = dict(type='box', group='2', friction='1.45 .003 .001', condim='4',
                      solref='.005 1', solimp='.98 .999 .0001')
        ET.SubElement(bar, 'geom', name='crossbar', size='.01 .146 .009',
                      pos='0 0 -.045', contype='4', conaffinity='1', **common)
        for side, y in [('L', .129), ('R', -.129)]:
            ET.SubElement(bar, 'geom', name='handle_'+side, size='.013 .018 .032',
                          pos=f'0 {y} -.005', contype='4', conaffinity='9', **common)
            for finger in ('1', '2'):
                jaw = world.find(f".//body[@name='jaw_{side}_{finger}']")
                pad = 'finger_'+side+'_'+finger+'_pad'
                ET.SubElement(jaw, 'geom', name=pad, size='.010 .0015 .012',
                              pos=' '.join(map(str, mounts[pad])),
                              contype='8', conaffinity='4', **common)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    assert model.opt.timestep == .002 and model.nu == 23
    assert abs(mj.mj_getTotalmass(model) - (.25 if payload else 0.) - 4.451820) < 1e-6
    return model, np.stack([mounts['cliff_tof_'+key] for key in TOFS])


class Actuators:
    """Command transport and actuator envelope. Parameters are simulation priors."""
    def __init__(self, model):
        self.model = model
        joints = model.actuator_trnid[:, 0]
        assert [model.joint(j).name for j in joints] == [
            'hip_pitch_L', 'knee_pitch_L', 'wheel_L', 'hip_pitch_R', 'knee_pitch_R',
            'wheel_R', 'kickstand_pitch', 'shoulder_pitch_L', 'shoulder_roll_L',
            'elbow_pitch_L', 'gripper_L', 'shoulder_pitch_R', 'shoulder_roll_R',
            'elbow_pitch_R', 'gripper_R', *('stewart_'+str(i) for i in range(1, 7)),
            'antenna_L', 'antenna_R']
        self.q = model.jnt_qposadr[joints]
        self.v = model.jnt_dofadr[joints]
        self.ranges = model.jnt_range[joints]
        self.max_force = model.actuator_forcerange[:, 1].copy()
        self.kp = np.array([72, 68, 0]*2+[35]+[22, 14, 17, 3400]*2+[14]*6+[.8]*2)
        self.kd = np.array([1.6, 1.2, 0]*2+[.6]+[.43, .27, .31, 6.]*2+[.105]*6+[.006]*2)
        self.dead = np.full(23, .003)
        self.dead[JAWS] = .0003
        self.dead[15:21] = .0006
        self.drag = np.array([.025, .025, 0]*2+[.02]+[.015, .015, .015, .2]*2+[.001]*6+[.0007]*2)
        self.speed = np.array([6.4, 6.4, 34]*2+[6.4]+[6.4, 6.4, 6.4, .11]*2+[8]*6+[10]*2)
        self.stall_amp = np.array([3.2, 3.2, 0]*2+[3.2]+[3.2, 3.2, 3.2, .75]*2+[1.1]*6+[.45]*2)
        self.groups = ([0, 1, 3, 4, 6], [7, 8, 9, 11, 12, 13, *range(15, 21)], [10, 14, 21, 22])
        self.rail_limits = np.array([14., 16.4, 3.])
        self.queue = np.zeros((11, 23))

    def reset(self, initial, battery, variation):
        self.queue[:] = initial
        self.cursor = 0
        self.bus = battery
        self.factor = variation
        self.voltage = np.full(23, min(11.6, battery-.2)/12)
        self.voltage[WHEELS] = battery/12.8
        self.voltage[[10, 14, 21, 22]] = 1.
        self.voltage[self.groups[1]] = np.clip(battery-.35, 9.87, 11.40)/12
        self.amps = np.zeros(3)
        self.regen_W = 0.

    def delayed(self, command):
        # 10 ticks on the serial servos. A 5 ms zero-order held wheel command
        # divides its first 2 ms integration interval equally between old and new.
        i = self.cursor
        self.queue[i] = command
        target = self.queue[(i-10) % 11].copy()
        target[WHEELS] = .5*(self.queue[(i-3) % 11, WHEELS]+self.queue[(i-2) % 11, WHEELS])
        self.cursor = (i+1) % 11
        return target

    def apply(self, data, command, brake):
        target = self.delayed(command)
        speed = data.qvel[self.v]
        err = target - data.qpos[self.q]
        err -= np.clip(err, -self.dead, self.dead)
        req = self.kp*err - self.kd*speed - self.drag*np.tanh(speed/.025)
        # Negative torque above the jaw limit opens the fingers, rather than crushing.
        req[JAWS] = np.clip(req[JAWS], -10., 10.)
        frac = np.sign(req)*speed/self.speed
        cap = self.max_force*np.clip(self.voltage-frac, 0., 1.)*self.factor
        force = np.clip(req, -cap, cap)
        # Voltage drive, back-EMF and bounded reverse current. Brake veto skips FIFO.
        w = speed[WHEELS]
        drive = 1.5*(target[WHEELS]*self.bus/12.8 - w/34.)
        if brake:
            drive = -np.sign(w)*np.minimum(.23*np.abs(w), .95)
            self.queue[:, WHEELS] = 0.
        opposing = (drive*w < 0)
        limit = np.where(opposing, np.minimum(1.1, .1+.23*np.abs(w)), 1.5)
        wheel = np.clip(drive, -limit, limit)
        power = float(np.minimum(wheel*w, 0.).sum())
        # Brake load consumes electrical energy if pack cannot accept it.
        self.regen_W = min(-.75*power, 6.5*self.bus)*np.clip((14.6-self.bus)/.4, 0, 1)
        force[WHEELS] = wheel
        current = self.stall_amp*np.abs(force)/self.max_force
        for j, idx in enumerate(self.groups):
            total = current[idx].sum()
            scale = self.rail_limits[j]/max(self.rail_limits[j], total)
            force[idx] *= scale
            self.amps[j] = total*scale
        data.ctrl[:] = np.clip(force, -self.max_force, self.max_force)
        return target
