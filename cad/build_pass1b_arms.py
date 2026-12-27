"""Pass 1B Part 2. All dimensions in mm. Source FCStd and Part 1 exports are read only."""
from __future__ import annotations
import FreeCAD as App
import Part
from pathlib import Path
import sys
import json
import math
import shutil
import numpy as np
from functools import lru_cache
import build_pass1a_base_torso as body
import build_pass1b_head as head
import pass1a_config as cfg
import stewart_ik as ik
import leg_fork as fork

V = App.Vector
OUT = cfg.CAD_DIR / "exports/gate1_final"
CACHE = cfg.CACHE_ROOT / "gate1"
FULL = cfg.CAD_DIR / "ALICE_Full_23DOF_Assembly.FCStd"
ARMS = cfg.SUBASM_DIR / "ALICE_Dual_Arms_4DOF.FCStd"
SOURCE = head.EXPORT_1B_DIR / "ALICE_1B1_Neutral_stl"
ORIGIN = np.array([4.,129.,88.])
ARM_LEN = 142.
MODES = ("standing_neutral", "parked_0w_kickstand", "slope_horizon_level",
         "forward_arm_grasp_250g", "stair_step_160mm", "fold_to_carry_pod")
X,Y,Z=np.eye(3)
I=np.eye(3)
ROLL_FRAME=np.column_stack((Y,X,-Z))
fuse=body.safe_fuse
cy=body.cyl_y
cx=body.cyl_x
cz=body.cyl_z


def rounded(x0,x1,y0,y1,z0,z1,r):
    blank = body.box(x0,x1,y0,y1,z0,z1)
    return blank.makeFillet(r, blank.Edges)


def rigid(sh, t, R=I):
    s=sh.copy()
    s.transformShape(head.orient_matrix(R,t),False)
    return s


def disk_y(x,z,a,b,r):
    return cy(x,z,a,b,r)


def clevis(bridge=22., thickness=6.):
    # Radiused U casting, 6 mm ears on both sides of the 35 mm servo.
    ears=[]
    for a,b in [(-17.7-thickness,-17.7),(21.7,21.7+thickness)]:
        arm=fuse([cy(0,0,a,b,13),body.box(0,bridge+8,a,b,-13,13)])
        arm=arm.cut(cy(0,0,a-1,b+1,2.18))
        ears.append(arm)
    web=body.box(bridge,bridge+8,-17.7,21.7,-13,13)
    casting=fuse([*ears,web])
    roots=[e for e in casting.Edges if abs(e.CenterOfMass.x-bridge)<.01 and abs(e.CenterOfMass.z)<.01 and e.Length>25]
    return casting.makeFillet(3.,roots)


def carry():
    grip=body.box(-39.5,-21.5,-54,54,70,90)
    return grip.makeFillet(4,[e for e in grip.Edges if e.Length>100])


def fem_input():
    folder=cfg.CACHE_ROOT/'fem'
    folder.mkdir(parents=True,exist_ok=True)
    for key,sh in [('carry',carry()),('shoulder',clevis())]:
        assert sh.isValid() and len(sh.Solids)==1
        sh.exportStep(str(folder/(key+'.step')))


def pose_angles(mode):
    # Pitch from horizontal forward. The elbow folds back beside the shoulder.
    return (0.,0.,40.) if mode==MODES[3] else (-136.,129.,15.)


def kinematics(mode):
    pitch,fore,gap=pose_angles(mode)
    P=ik.rpy_matrix(0,pitch,0)
    F=ik.rpy_matrix(0,fore,0)
    elbow=ORIGIN+P@X*ARM_LEN
    return P,F,elbow,gap


def write_frames():
    P,F,e,gap=kinematics(MODES[0])
    joints={}
    mapping={'carry_arch':'torso'}
    for side,sign in [('L',1),('R',-1)]:
        mirror=np.diag([1,sign,1])
        def coord(p):
            return (mirror@p+Z*(195+cfg.TORSO_Z_BASE)).tolist()
        for k,c,axis,parent,child,limits in [
            ('shoulder_pitch',ORIGIN,Y,'torso','shoulder_'+side,[-.5,3.8]),
            ('shoulder_roll',ORIGIN+58*(P@X),sign*(P@X),'shoulder_'+side,'upper_arm_'+side,[-.7,.7]),
            ('elbow_pitch',e,Y,'upper_arm_'+side,'forearm_'+side,[-.28,2.5])]:
            joints[k+'_'+side]=dict(origin_mm=coord(c),axis=axis.tolist(),parent=parent,child=child,type='revolute',range=limits)
        for j in [1,2]:
            name='gripper_'+side
            child=f'jaw_{side}_{j}'
            rec=dict(origin_mm=coord(e+F@np.array([101.,0.,14.])),axis=(sign*(3-2*j)*Y).tolist(),
                     parent='forearm_'+side,child=child,type='prismatic',range=[0.,.025])
            if j==2:
                rec.update(mimic=name,multiplier=1)
                name+='__opposed'
            joints[name]=rec
        for k,child in [('shoulder_pitch','shoulder_'),('shoulder_roll','upper_arm_'),('elbow_pitch','forearm_')]:
            key=k+'_'+side
            for suffix in ('_horn','_linkage_pin','_pivot_pin','_cap'):
                mapping[key+suffix]=child+side
            mapping['drive_'+key]=joints[key]['parent']
            mapping[key+'_cowl']=joints[key]['parent']
            mapping[child+side]=child+side
        mapping['shoulder_mount_'+side]='torso'
        for name in ['drive_gripper_'+side,'grasp_'+side,'gripper_'+side+'_horn','gripper_'+side+'_coupler',
                     'gripper_'+side+'_linkage_pin','gripper_'+side+'_pivot_pin','knuckle_'+side]:
            mapping[name]='forearm_'+side
        for j in [1,2]:
            name=f'finger_{side}_{j}'
            mapping[name+'_pin']='forearm_'+side
            for suff in ['','_pad','_rack']:
                mapping[name+suff]=f'jaw_{side}_{j}'
    (OUT/'arm_frames.json').write_text(json.dumps(dict(joints=joints,part_links=mapping),indent=2))


def capsule_x(x0,x1,width,height,tip=.77):
    # Elliptic stations on planes normal to the link. Small shoulders soften the tapers.
    wires=[]
    for t,s in [(0,.74),(.085,.94),(.32,1.),(.72,.92),(1,tip)]:
        ell=Part.Ellipse(V(),max(width,height)*s,min(width,height)*s).toShape()
        ell.rotate(V(),V(0,1,0),90)
        if width>height:
            ell.rotate(V(),V(1,0,0),90)
        ell.translate(V(x0+(x1-x0)*t,0,0))
        wires.append(Part.Wire(ell))
    return Part.makeLoft(wires,True,False)


def horn25():
    # 25 lands at the root spline, joined to a turned aluminum flange.
    points=[]
    for i in range(25):
        for da,r in [(0,5.1),(.24,5.55),(.56,5.55),(.8,5.1)]:
            a=2*math.pi*(i+da)/25
            points.append(V(r*math.cos(a),17.5,r*math.sin(a)))
    spline=Part.Face(Part.makePolygon(points+points[:1])).extrude(V(0,1.4,0))
    return spline.fuse(cy(0,0,18.9,21.5,10)).cut(cy(0,0,17,22,2.12))


def servo_parts():
    servo=rounded(-12.35,12.35,-17.5,17.5,-33.85,11.35,1.5)
    cowl=rounded(-15.25,15.25,-17.45,17.45,-36.35,14.,5.).cut(
        body.box(-12.55,12.35,-18,18,-33.85,11.35))
    return servo,cowl


@lru_cache(None)
def bearings():
    # Flush spline engagement, separate moving clevis and collared idler.
    pin=fuse([cy(0,0,17.5,29,2),cy(0,0,27.9,29,4.5)])
    passive=fuse([cy(0,0,-25.3,-17.5,2),cy(0,0,-25.3,-23.9,4.4)])
    cap=body.make_dome_cap_y(0,0,27.7,32,12.5).cut(cy(0,0,27.,29.3,4.7))
    return {'_horn':(horn25(),'horn_alum'),'_linkage_pin':(pin,'bearing_steel'),
            '_pivot_pin':(passive,'bearing_steel'),'_cap':(cap,'pearl_white')}


def mount():
    # Offset saddle bypasses the moving inner ear. The circular pilot seats
    # in the existing shoulder port. Bottom web keys into the servo casing.
    stem=cy(4,88,93.2,99.5,5.25)
    foot=rounded(-6,14,97,102,55,94,2)
    shoe=rounded(-6,14,99,111.5,57,67,1.4)
    return fuse([stem,foot,shoe,cy(4,88,93.2,98.2,6.)])


def tooth_gear():
    pts=[]
    for i in range(20):
        for frac,r in [(-.47,8.75),(-.24,9.1),(-.11,10.9),(.11,10.9),(.24,9.1),(.47,8.75)]:
            a=math.pi*(i+frac)/10
            pts.append(V(78+r*math.cos(a),r*math.sin(a),7.3))
    return Part.Face(Part.makePolygon(pts+pts[:1])).extrude(V(0,0,5.4)).cut(cz(78,0,7,13,1.65))


def rack(sign):
    def point(x,y):
        return V(78+sign*x,sign*y,7.4)
    pts=[point(14,-34.5),point(11.25,-34.5)]
    for i in range(-11,4):
        center=math.pi*(i+.5)
        for dy,x in [(-1.05,11.25),(-.42,9.25),(.42,9.25),(1.05,11.25)]:
            pts.append(point(x,center+dy))
    pts.extend([point(11.25,14),point(14,14)])
    bar=Part.Face(Part.makePolygon(pts+pts[:1])).extrude(V(0,0,5.2))
    # Integral raised carriage lands above the other rack.
    post=body.box(89.25,92,8,14,12.6,16) if sign>0 else body.box(64,66.75,-14,-8,12.6,16)
    return bar.fuse(post).removeSplitter()


def hand(gap):
    parts={}
    travel=(gap-15)/2
    motor=rounded(62,86,-6.5,6.5,-18,3,1.3)
    horn=cz(78,0,3,7.1,6.).cut(cz(78,0,2,8,1.6))
    pin=cz(78,0,3,14.2,1.5).fuse(cz(78,0,12.9,14.2,3))
    gear=tooth_gear()
    gear.rotate(V(78,0,0),V(0,0,1),math.degrees(travel/10))
    parts['drive_gripper_S']=(motor,'charcoal')
    parts['gripper_S_horn']=(horn,'horn_alum')
    parts['gripper_S_linkage_pin']=(pin,'bearing_steel')
    parts['gripper_S_coupler']=(gear,'horn_alum')
    # Grounded guide deck with flanking rail pedestals and a rear idler.
    guide=rounded(60,106,-48,48,3.2,7.,1.65).cut(cz(78,0,2,8,6.25))
    posts=[rounded(96,106,a,a+4,6,21,1.5) for a in (-48,44)]
    guide=fuse([guide,*posts]).cut(cy(101,14,-52,52,2.6))
    parts['grasp_S']=(guide,'pearl_white')
    parts['gripper_S_pivot_pin']=(cz(78,0,-20.5,-18,3.),'bearing_steel')
    # The wrist heel seats on the motor pod. Its broad load path bypasses
    # the moving fingers, racks and rail when braced against a flat floor.
    heel=rounded(59,89,-11,11,-26,-21,2.)
    for x in (65,71,77,83):
        heel=heel.cut(cy(x,-26,-12,12,.65))
    parts['knuckle_S']=(heel,'charcoal_soft')
    for j,s in [(1,1),(2,-1)]:
        prefix=f'finger_S_{j}'
        a,b=(0.,49.) if s==1 else (-49.,0.)
        rail=cy(101,14,a,b,2.45)
        collar=cy(101,14,48,49,4) if s==1 else cy(101,14,-49,-48,4)
        parts[prefix+'_pin']=(rail.fuse(collar),'bearing_steel')
        parts[prefix+'_rack']=(rigid(rack(s),s*Y*travel),'charcoal')
        # Sliding spine carries a soft, textured parallel face.
        spine=rounded(95,137,9.5,19,8,24,4.)
        strap=rounded(87 if s==1 else 62,101,8,16,16,21,1.35)
        finger=spine.fuse(strap).cut(cy(101,14,6,22,2.62))
        pad=rounded(111,135,7.9,9.5,10,22,.65)
        ribs=[cz(x,8.25,11,21,.75) for x in range(113,135,3)]
        pad=fuse([pad,*ribs])
        for suffix,sh,col in [('',finger,'pearl_white'),('_pad',pad,'charcoal')]:
            if s<0:
                sh=body.mirror_y(sh)
            parts[prefix+suffix]=(rigid(sh,s*Y*travel),col)
    return parts


@lru_cache(None)
def left_arm(mode):
    P,F,e,gap=kinematics(mode)
    parts={}
    def add(name,shape,color,origin=ORIGIN,rot=I):
        parts[name]=(rigid(shape,origin,rot),color)
    srv,cowl=servo_parts()
    roll=ORIGIN+58*P[:,0]
    for tag,point,casing,ears in [
        ('shoulder_pitch_L',ORIGIN,I,P),
        ('shoulder_roll_L',roll,P@ROLL_FRAME,P@ROLL_FRAME),
        ('elbow_pitch_L',e,P@ik.rpy_matrix(0,90,0),F)]:
        add('drive_'+tag,srv,'charcoal',point,casing)
        cover=cowl
        if tag=='elbow_pitch_L':
            # Through pocket in the back wall for the upper-arm drive key.
            cover=cowl.cut(body.box(-9.2,9.2,-10.2,10.2,-37,-33.7))
        add(tag+'_cowl',cover,'charcoal_soft',point,casing)
        for suffix,(sh,col) in bearings().items():
            add(tag+suffix,sh,col,point,ears)
    parts['shoulder_mount_L']=(mount(),'charcoal')
    bracket=fuse([clevis(),rounded(23,31,-10,10,6,33,2),rounded(26,40.5,-10,10,22,33,2)])
    add('shoulder_L',bracket,'pearl_white',ORIGIN,P)
    shoulder=rigid(clevis(),58*X,ROLL_FRAME)
    sleeve=capsule_x(90.2,105.65,18.,16.)
    sleeve=sleeve.cut(capsule_x(89.8,106.,15.2,13.2))
    key=rounded(103,108.15,-10,10,-9,9,1.2)
    key=key.cut(body.box(105.6,109,-19,19,-20,20).cut(body.box(105.,110,-12,12,-10,10)))
    link=fuse([shoulder,rounded(82,96,13,25,-8,8,2),sleeve,key])
    add('upper_arm_L',link,'pearl_white',ORIGIN,P)
    # Tapered forearm shell blends into the wrist servo pod.
    fair=capsule_x(29.,94.,19.,18.)
    fair=fair.cut(capsule_x(31.,92.,16.,15.)).cut(body.box(59,107,-35,35,3,28))
    pod=rounded(57,91,-11,11,-21,3,3)
    pod=pod.cut(body.box(62,86,-6.5,6.5,-18,5)).cut(cz(78,0,-23,-17,3.15))
    fair=fair.cut(body.box(61.9,86.1,-6.6,6.6,-18.1,6)).cut(cz(78,0,-23,-17,3.15))
    from release_loops import forearm
    add('forearm_L',forearm(fuse([clevis(),fair,pod])),'pearl_white',e,F)
    for nm,(sh,col) in hand(gap).items():
        add(nm.replace('_S','_L'),sh,col,e,F)
    return parts


def pair(mode):
    left=left_arm(mode)
    right={name.replace('_L','_R'):(body.mirror_y(sh),col) for name,(sh,col) in left.items()}
    return {**left,**right}


def load_fc(path,colors):
    doc=App.openDocument(str(path))
    try:
        return {o.Name:(o.Shape.copy(),colors[o.Name]['color_key']) for o in doc.Objects}
    finally:
        App.closeDocument(doc.Name)


@lru_cache(None)
def base():
    return load_fc(head.COMBINED_1B_FCSTD,json.loads((SOURCE/'part_colors.json').read_text()))


def quick(parts):
    from verify_pass1b_head import check_interferences
    for n,(s,_) in parts.items():
        if len(s.Solids)!=1 or not s.isValid() or s.Volume<=0:
            print(n,len(s.Solids),s.isValid(),s.Volume,flush=True)
    print(check_interferences(parts,'test'),flush=True)


@lru_cache(None)
def rear():
    original=rigid(base()['torso_rear_service_shell'][0],-Z*231.05)
    # Replace the shallow lip with an open-backed finger tunnel. The two
    # cheeks carry the bridge load into the split shell and bulkhead.
    tunnel=body.box(-112,-21.3,-45,45,43,103)
    cheeks=[body.box(-64,-22.1,a,b,42,103) for a,b in [(-55,-45),(45,55)]]
    sh=fuse([original,*cheeks]).cut(tunnel).cut(carry())
    # Join the six seam sockets and trimmed webs into the pocket walls.
    joins=[body.box(-84.,-53.,-46,46,40,43)]
    for side in (-1,1):
        for z in (54.,76.):
            joins.append(cx(side*80,z,-49.,-28.,2.7))
    sh=fuse([sh,*joins]).common(body.loft_smooth(cfg.TORSO_UPPER_SECTIONS,power=2.,n_pts=64))
    return body.ensure_valid('rear',sh)


def torso_extras(mode):
    return {'torso_rear_service_shell':(rear(),'pearl_rear'),'carry_arch':(carry(),'charcoal_soft'),
            **pair(mode)}

@lru_cache(None)
def reinforced():
    return fork.local()


def knee_step():
    for n,file in [('knee_pitch_L_servo_cowl','knee'),('shank_L','tibia')]:
        reinforced()[n][0].exportStep(str(cfg.CACHE_ROOT/'fem'/(file+'.step')))

def clevis_print(bed):
    # The assembled part and FEM represent the bonded union. The print STL
    # contains two distinct bodies with their mating planes flat on XY.
    halves=fork.split_cheeks(reinforced()['knee_pitch_L_servo_cowl'][0])
    for side in 'LR':
        plate=[]
        for i,half in enumerate(halves):
            sh=half.copy() if side=='L' else body.mirror_y(half)
            sh.exportStep(str(bed/f'knee_pitch_{side}_cheek_{i+1}.step'))
            sh.rotate(V(),V(0,1,0),90 if i==0 else -90)
            bb=sh.optimalBoundingBox()
            sh.translate(V(i*75-bb.XMin,-bb.YMin,-bb.ZMin))
            plate.append(sh)
        Part.makeCompound(plate).exportStl(str(bed/f'knee_pitch_{side}_servo_cowl.stl'),.1)


def replace_legs(parts):
    b=stance(MODES[0])['base']
    knee,R=knee_pose(b,'L')
    thigh=ik.rpy_matrix(0,b['q_hip_L'],0)
    for n,(sh,col) in reinforced().items():
        t=Z*195 if n.startswith('thigh_') else knee
        v=rigid(sh,t,thigh if leg_frame(n)=='thigh' else R)
        parts[n]=(v,col)
        parts[n.replace('_L','_R')]=(body.mirror_y(v),col)
    # Turn the tread lug crests to the specified 110 mm swept diameter.
    tire=parts['wheel_L_wheel'][0].common(cy(0,55,115,148,55))
    parts['wheel_L_wheel']=(tire,'charcoal')
    parts['wheel_R_wheel']=(body.mirror_y(tire),'charcoal')
    return parts


def stance(mode):
    standard=ik.build_pass1b_poses()
    conf=standard.get(mode,standard[MODES[0]]).copy()
    base_cfg=conf['base'].copy()
    if mode==MODES[1]:
        base_cfg=cfg.build_poses()[mode].copy()
        for side in 'LR':
            base_cfg['q_hip_'+side],base_cfg['q_knee_'+side]=cfg.solve_leg_ik(-56,-95)
    elif mode==MODES[4]:
        base_cfg['hip_z']=271.
        for side,x,z in [('L',60.,215.),('R',-60.,55.)]:
            base_cfg['q_hip_'+side],base_cfg['q_knee_'+side]=cfg.solve_leg_ik(x,z-271.)
    conf['base']=base_cfg
    return conf


def leg_frame(n):
    if n.startswith(('kickstand_','parking_stand')):
        return 'kick'
    if n.startswith(('thigh_','hip_pitch_','drive_knee_')) or n.endswith(('_servo_cowl','_idler_bearing')):
        return 'thigh'
    if n.startswith(('shank_','wheel_','knee_pitch_','drive_wheel_')):
        return 'shank'
    return 'body'


def knee_pose(b,side):
    a,c=b['q_hip_'+side],b['q_knee_'+side]
    (x,z),_=cfg.forward_leg_fk(a,c)
    return np.array([x,0,b['hip_z']+z]),ik.rpy_matrix(0,a+c,0)


@lru_cache(None)
def revised_base():
    parts=base().copy()
    door,col=parts['pelvis_battery_door']
    rails=[rounded(x,x+12,-30,30,162.,163.5,.65) for x in (-70.,30.)]
    parts['pelvis_battery_door']=(fuse([door,*rails]),col)
    camera_seats(parts,ik.solve_stewart_ik(),195.)
    replace_legs(parts)
    parts.update(body.pose_torso_parts(torso_extras(MODES[0]),195.))
    from precision_mechanics import adapt
    import knee_service
    raw={n:sh for n,(sh,col) in parts.items()}
    knee_service.neutral(raw)
    for n,sh in raw.items():parts[n]=(sh,parts[n][1])
    parts['head_visor']=(parts['head_visor'][0],'obsidian_smoked')
    parts=adapt(parts)
    from release_loops import openings,get_angles
    raw={n:s for n,(s,_) in parts.items()}
    openings(raw)
    for n in ['pelvis','torso']:parts[n]=raw[n],parts[n][1]
    for n,s in get_angles({k:np.eye(4) for k in raw}).items():parts[n]=(s,'amber_led')
    head_parts,sol=head.build_stewart_and_head_in_torso(stance(MODES[0]))
    for n,entry in body.pose_torso_parts(head_parts,195).items():
        if n.startswith(('drive_stewart','antenna_','spring_')) or (n.startswith('stewart_') and n.endswith('_horn')):parts[n]=entry
    return parts


def camera_seats(parts,sol,h):
    # Stereo back plates transfer lens loads to the flat inner floor.
    bracket=fuse([rounded(11,16,26,32,3,71,1.25),rounded(11,39.5,26,33,65,72,1.25)])
    for side in 'LR':
        sh=bracket if side=='L' else body.mirror_y(bracket)
        parts['head_camera_seat_'+side]=(rigid(sh,sol['t']+(cfg.TORSO_Z_BASE+h)*Z,sol['R']),'charcoal')


@lru_cache(None)
def neck_pose(mode):
    if mode in (MODES[2],MODES[5]):
        pc=stance(mode)
        local,sol=head.build_stewart_and_head_in_torso(pc)
        world=body.pose_torso_parts(local,pc['base']['hip_z'])
        camera_seats(world,sol,pc['base']['hip_z'])
        return world,sol
    return {},ik.solve_stewart_ik()


def rotation_delta(b,side,kind):
    ref=stance(MODES[0])['base']
    h=b['hip_z']
    if kind=='kick':
        angle=0 if b['q_kick']=='retracted' else b['q_kick']-90.
        point=np.array([93.,0.,-20.])
        rot=ik.rpy_matrix(0,angle,0)
        return point+Z*h-rot@(point+195*Z),rot
    if kind=='shank':
        k0,r0=knee_pose(ref,side)
        k,r=knee_pose(b,side)
        rot=r@r0.T
        return k-rot@k0,rot
    if kind=='thigh':
        rot=ik.rpy_matrix(0,b['q_hip_'+side]-ref['q_hip_'+side],0)
        return h*Z-rot@(195*Z),rot
    return Z*(h-195.),I


def assemble(mode,lean=0.,payload=False,neutral=None):
    pc=stance(mode)
    b=pc['base']
    parts={}
    for n,(sh,col) in (neutral or revised_base()).items():
        side='R' if '_R' in n else 'L'
        t,r=rotation_delta(b,side,leg_frame(n))
        parts[n]=(rigid(sh,t,r),col)
    neck,sol=neck_pose(mode)
    parts.update(neck)
    if mode!=MODES[0]:
        import knee_service
        for side,sg in [('L',1),('R',-1)]:
            (x,z),(wx,wz)=cfg.forward_leg_fk(b['q_hip_'+side],b['q_knee_'+side])
            h=b['hip_z']
            flex,_=knee_service.fit(V(0,0,h),V(x,0,h+z),V(wx,0,h+wz),sg,side)
            for n,sh in flex.items():parts[n]=(sh,parts[n][1])
    if mode==MODES[3]:
        parts.update({k:v for k,v in body.pose_torso_parts(pair(mode),195).items()
                      if not k.startswith('shoulder_mount_')})
        if payload:
            parts['test_payload_250g']=(cx(129,335.05,258.,278.,20.),'amber_led')
    # Handoff pitches only the body about the hips. Keep both tire centers fixed.
    angle=pc['body_pitch_deg']+lean
    if abs(angle)>1e-7:
        for n,(sh,col) in parts.items():
            if lean and leg_frame(n) in ('shank','thigh'):
                continue
            parts[n]=(body.rot_y(sh,angle,cz=b['hip_z']),col)
    if 'loom_arm_L' in parts and mode!=MODES[0]:
        import release_loops as rl
        P,F,_,_=kinematics(mode)
        for side,sg in [('L',1),('R',-1)]:
            q=math.radians(b['q_hip_'+side]-lean)
            for n,s in rl.make(q,P,F,sg).items():
                t=rigid(s,(b['hip_z']-195.)*Z)
                parts[n]=(body.rot_y(t,angle,cz=b['hip_z']),'amber_led')
    return parts,sol


def mass_geometry(parts):
    result={}
    for n,(sh,_) in parts.items():
        c=np.array(sh.CenterOfGravity)
        J=np.zeros((3,3))
        for solid in sh.Solids:
            d=np.array(solid.CenterOfMass)-c
            J+=np.array(solid.MatrixOfInertia.A).reshape(4,4)[:3,:3]+solid.Volume*(np.dot(d,d)*I-np.outer(d,d))
        result[n]=dict(com_mm=c.tolist(),volume_mm3=sh.Volume,inertia_per_mass_mm2=(J/sh.Volume).tolist())
    (OUT/'cad_geometry.json').write_text(json.dumps(result,indent=2))


def export(parts,mode):
    folder=OUT/(mode+'_stl')
    folder.mkdir(exist_ok=True)
    colors={}
    for n,(sh,c) in parts.items():
        if mode==MODES[0] and n in base() and sh is base()[n][0]:
            shutil.copyfile(SOURCE/(n+'.stl'),folder/(n+'.stl'))
        else:
            sh.exportStl(str(folder/(n+'.stl')),.15)
        colors[n]=dict(color_key=c,rgba=cfg.COLORS[c])
    (folder/'part_colors.json').write_text(json.dumps(colors,indent=2))


def saved_camera():
    import zipfile,xml.etree.ElementTree as ET
    if FULL.exists():
        with zipfile.ZipFile(FULL) as src:
            return ET.fromstring(src.read('GuiDocument.xml')).find('Camera').attrib['settings']
    return json.loads((cfg.CAD_DIR/'leg_baseline.json').read_text())['camera']


def preserve_camera(camera):
    import zipfile,xml.etree.ElementTree as ET
    temp=cfg.CACHE_ROOT/'fork/camera.FCStd'
    temp.parent.mkdir(exist_ok=True)
    with zipfile.ZipFile(FULL) as src,zipfile.ZipFile(temp,'w') as dst:
        for record in src.infolist():
            data=src.read(record)
            if record.filename=='GuiDocument.xml':
                tree=ET.fromstring(data)
                tree.find('Camera').set('settings',camera)
                data=ET.tostring(tree,encoding='utf-8',xml_declaration=True)
            dst.writestr(record,data)
    temp.replace(FULL)


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    write_frames()
    parts=revised_base()
    for n,(sh,_) in parts.items():
        if not sh.isValid() or sh.Volume<=0:
            raise ValueError(n)
        if len(sh.Solids)>1:
            print('compound',n,len(sh.Solids),flush=True)
    print('CAD',len(parts),flush=True)
    # Publish from the assembled world solids, with the same subassembly
    # frames as the interface audit. Keep the loom in its service group.
    for dst in [ARMS,cfg.PELVIS_FCSTD,cfg.TORSO_FCSTD,head.HEAD_SUBASM_FCSTD]:
        doc=App.openDocument(str(dst))
        try:
            members={obj.Name for obj in doc.Objects if hasattr(obj,'Shape')}
        finally:
            App.closeDocument(doc.Name)
        if dst==ARMS:members.update(['loom_arm_L','loom_arm_R'])
        if dst==cfg.PELVIS_FCSTD:members.update(['loom_hip_L','loom_hip_R'])
        offset=-231.05*Z if dst in [cfg.TORSO_FCSTD,head.HEAD_SUBASM_FCSTD] else np.zeros(3)
        group={k:(rigid(parts[k][0],offset),parts[k][1]) for k in sorted(members)}
        body.save_fcstd(dst,dst.stem,group)
    camera=saved_camera()
    body.save_fcstd(FULL,'ALICE_Full_23DOF_Assembly',parts)
    preserve_camera(camera)
    assert saved_camera()==camera
    mass_geometry(parts)
    export(parts,MODES[0])
    # Slice the femurs on their outward planar face with no automatic reorientation.
    bed=OUT/'print_xy'
    bed.mkdir(exist_ok=True)
    clevis_print(bed)
    for side in 'LR':
        sh=reinforced()['thigh_L'][0].copy()
        if side=='R':sh=body.mirror_y(sh)
        sh.rotate(V(),V(1,0,0),-90 if side=='L' else 90)
        sh.translate(V(0,0,-sh.optimalBoundingBox().ZMin))
        sh.exportStl(str(bed/('thigh_'+side+'.stl')),.12)
    fem_input()
    knee_step()
    print('Saved full assembly',flush=True)


if __name__=='__main__':
    main()
