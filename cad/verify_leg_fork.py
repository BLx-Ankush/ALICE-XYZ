"""Independent dimensions and interference probes on the saved production B-Reps."""
import FreeCAD as App
import Part
import math
import numpy as np
from verify_full_alice_gate1 import (neutral_parts, digest, FULL, body, MODES, save,
                                     stance, fork, saved_camera, ik, OUT)

V=App.Vector
Y=V(0,1,0)


def axis(shape,radius,near):
    candidates=[f.Surface for f in shape.Faces if isinstance(f.Surface,Part.Cylinder)
                and abs(f.Surface.Radius-radius)<1e-5 and abs(f.Surface.Axis.y)>.999999]
    center=min(candidates,key=lambda c:(c.Center-near).cross(Y).Length).Center
    return V(center.x,0,center.z)


def measure(parts,side):
    sign=1 if side=='L' else -1
    def get(pattern):
        return parts[pattern.replace('@',side)][0]
    thigh=get('thigh_@')
    shank=get('shank_@')
    guard=get('wheel_@_fender')
    tire=get('wheel_@_wheel')
    hip=axis(thigh,2.15,V(0,0,195))
    knee=axis(get('knee_pitch_@_idler_bearing'),7,V(-91,0,125))
    wheel=axis(get('shank_@_bearing'),11,V(0,0,55))
    errors=[(hip-V(0,0,195)).Length,(wheel-V(0,0,55)).Length]
    for name,r,c in [('hip_pitch_@_linkage_pin',2,hip),
                     ('knee_pitch_@_servo_cowl',7+fork.KNEE_FIT_MM/2,knee),
                     ('knee_pitch_@_output_horn',7,knee),
                     ('knee_pitch_@_inner_pivot_pin',4,knee),('shank_@',4.08,knee),
                     ('shank_@',11+fork.HUB_FIT_MM/2,wheel),('wheel_@_axle',4,wheel),
                     ('wheel_@_fender',62,wheel),('wheel_@_wheel',55,wheel)]:
        errors.append((axis(get(name),r,c)-c).Length)
    # Check the entire solid of revolution, including lug crests. Using a
    # full cylinder also covers the space between tread blocks at every phase.
    b=tire.optimalBoundingBox()
    sweep=Part.makeCylinder(55,b.YLength,wheel+b.YMin*Y,Y)
    beyond=tire.cut(sweep)
    overflow=0. if beyond.isNull() else abs(beyond.Volume)
    radial=sweep.distToShape(guard)[0]
    closest=sweep.distToShape(shank)[0]
    inner,outer=sorted([sign*b.YMin,sign*b.YMax])
    planes=[sign*f.CenterOfMass.y for f in shank.Faces if isinstance(f.Surface,Part.Plane)
            and abs(f.normalAt(0,0).y)>.999999 and f.Area>500]
    gaps=[inner-max(y for y in planes if y<=inner),min(y for y in planes if y>=outer)-outer]
    # The two solids split a continuous flexible service loop at its midpoint.
    wire=get('shank_@_wire')
    q=stance(MODES[0])['base']
    thigh_rot=App.Rotation(Y,q['q_hip_'+side])
    def waist(x,y):
        return hip+thigh_rot.multVec(V(x,sign*y,-35.25))
    webs=[Part.makeLine(waist(x,93),waist(x,105)).common(thigh).Length for x in [-6,0,6]]
    rims=[]
    for y in (94.401,103.399):
        section=Part.makeLine(waist(-23,y),waist(23,y)).common(thigh)
        rims.extend(e.Length for e in section.Edges)
    def holes(part,center,radius,pcd):
        points=set()
        for f in part.Faces:
            c=f.Surface
            if isinstance(c,Part.Cylinder) and abs(c.Radius-radius)<1e-5 and abs(c.Axis.y)>.999999:
                v=c.Center-center
                if abs(v.cross(Y).Length-pcd/2)<.001:
                    points.add((round(v.x,5),round(v.z,5)))
        return points
    bolt_patterns=[]
    for mating,c,r,diameter in [('knee_pitch_@_output_horn',knee,1.65,34),
                                ('shank_@_retainer',wheel,1.55,32)]:
        p=holes(shank,c,r,diameter)
        if len(p)==4 and p==holes(get(mating),c,r,diameter):
            bolt_patterns.append(diameter)
    moving=wire
    stationary=get('thigh_@_wire')
    loops=[f.Surface for obj in [moving,stationary] for f in obj.Faces if isinstance(f.Surface,Part.Toroid)]
    radius=min((x.MajorRadius for x in loops),default=0)
    length=(moving.Volume+stationary.Volume)/(math.pi*3**2)
    path_ok=(len(loops)>=2 and all(abs(x.MinorRadius-3)<1e-6 for x in loops) and
             radius>=15 and abs(length-350)<.01 and
             all(obj.distToShape(get('knee_pitch_@_linkage_pin'))[0]>0 for obj in [moving,stationary]))
    overlap=abs(stationary.common(moving).Volume)
    contact=stationary.distToShape(moving)[0]
    # Replay the prescribed lean independently of the mass-balanced solution.
    # Handoff fixes the entire leg chain and pitches only the body.
    pelvis=body.rot_y(get('pelvis'),-24.64,cz=195)
    lean_gaps={name:pelvis.distToShape(part)[0] for name,part in
               [('fork',shank),('fender',guard),('bearing',get('shank_@_bearing'))]}
    joined=abs(shank.common(guard).Volume)
    R=ik.rpy_matrix(0,-24.64,0)
    lens=get('cliff_tof_R@')
    d=R@np.array(next(f.Surface.Axis for f in lens.Faces if isinstance(f.Surface,Part.Cylinder)))
    a=R@(np.array(lens.CenterOfGravity)-[0,0,195])+[0,0,195]+2.275*d
    sight=Part.makeLine(V(*(a+d*10)),V(*(a-d*a[2]/d[2])))
    sight_gap=sight.distToShape(shank)[0]
    # Verify local STEP halves terminate at X=0. The existing centered
    # case and mounting ears can enter from the open split faces.
    halves=[Part.read(str(OUT/'print_xy'/f'knee_pitch_{side}_cheek_{i}.step')) for i in (1,2)]
    shell=get('knee_pitch_@_servo_cowl')
    seam=halves[0].common(halves[1]).Volume
    vol_error=abs(sum(h.Volume for h in halves)-shell.Volume)
    seam_length=halves[0].section(halves[1]).Length
    split_ok=(all(h.isValid() and len(h.Solids)==1 for h in halves) and
              abs(halves[0].optimalBoundingBox().XMax)<.001 and
              abs(halves[1].optimalBoundingBox().XMin)<.001 and
              abs(seam)<.001 and vol_error<.001 and seam_length>0)
    spans=[(knee-hip).Length,(wheel-knee).Length]
    passed=(len(rims)==4 and min(rims)>=3 and min(webs)>=2.5 and bolt_patterns==[34,32]
            and split_ok and sight_gap>=2 and max(errors)<.001 and all(abs(v-115)<.001 for v in spans)
            and abs(radial-7)<.001 and min(gaps)>=3 and closest>=3 and overflow<=.001
            and path_ok and contact<.01 and overlap<=.001 and joined<=.001 and min(lean_gaps.values())>0)
    return dict(passed=passed,spans_mm=spans,axis_error_mm=max(errors),tire_overflow_mm3=overflow,
                waist_web_mm=webs,waist_flange_mm=rims,matched_4_bolt_PCD_mm=bolt_patterns,
                spin_clearance_mm=closest,side_gaps_mm=gaps,fender_radial_mm=radial,
                lean_pelvis_gaps_mm=lean_gaps,fork_fender_overlap_mm3=joined,
                clevis_split_ok=split_ok,split_volume_error_mm3=vol_error,lean_rear_tof_gap_mm=sight_gap,
                lead_split_gap_mm=contact,lead_split_overlap_mm3=overlap,cable_arc_on_solid=path_ok,
                cable_centerline_radius_mm=radius,cable_length_mm=length)


def run():
    parts=neutral_parts()
    checks={}
    for s in 'LR':
        checks[s]=measure(parts,s)
        print(s,checks[s],flush=True)
    report=dict(assembly_sha256=digest(FULL),camera=saved_camera(),sides=checks,
                lean_deg=-24.64,passed=all(v['passed'] for v in checks.values()),
                assumptions=['Finished 110 mm tread swept continuously about the axle.',
                             'Flexible protected loop with swiveling overmolds. Connector internals and fatigue untested.'])
    save('leg_geometry.json',report)
    if not report['passed']:
        raise SystemExit(2)

if __name__=='__main__':
    run()
