"""Double shear leg parts. Left local frames use Y as shaft axis and -Z along links (mm)."""
import FreeCAD as App
import Part, math
import build_pass1a_base_torso as b
import pass1a_config as cfg
V=App.Vector
Y=V(0,1,0)
cy,box,fuse=b.cyl_y,b.box,b.safe_fuse
# Diametral fits on finished seats. Negative allowance means pre-assembly interference.
KNEE_FIT_MM=.08
HUB_FIT_MM=.10
WHEEL_Z=-115.
GUARD_R=cfg.GUARD_RADII[0]
GUARD_ENDS=cfg.GUARD_ANGLES
A=math.degrees(math.acos(70./115))
WIRE_R=13.
IDLER_FACE=54.2
_,INNER_OUT,OUTER_IN,OUTER_FACE=cfg.FORK_STACK
WHITE='pearl_white'
STEEL='bearing_steel'

def round_y(x0,x1,y0,y1,z0,z1,r):
    block=box(x0,x1,y0,y1,z0,z1)
    return block.makeFillet(r,[e for e in block.Edges if abs(e.Length-(y1-y0))<1.e-5 and e.BoundBox.YLength>1.e-4])

def pocket_tool(width,floor,z0,z1,corner,outward=1):
    # Roll a true R4 floor on an overlength cutter before trimming it with
    # the shallow face. Allow for the setback of the arc at the surface.
    a,d=sorted([floor,floor+outward*8])
    tool=round_y(-width/2,width/2,a,d,z0,z1,corner)
    edges=[e for e in tool.Edges if abs(e.CenterOfMass.y-floor)<1e-6]
    return tool.makeFillet(4.,edges)

def arcwall(r,s,y0,y1,z,a0,a1):
    def v(r,a):
        a=math.radians(a)
        return V(r*math.sin(a),y0,z+r*math.cos(a))
    def arc(r,a,b):
        return Part.Arc(v(r,a),v(r,(a+b)/2),v(r,b)).toShape()
    wire=Part.Wire([arc(s,a0,a1),Part.makeLine(v(s,a1),v(r,a1)),arc(r,a1,a0),Part.makeLine(v(r,a0),v(s,a0))])
    return Part.Face(wire).extrude(Y*(y1-y0))

def seat(sh,z,y0,y1,r,fit):
    rad=r+fit/2
    return sh.cut(cy(0,z,y0-.5,y1+.5,rad)).cut(Part.makeCone(rad+.6,rad,.6,V(0,y0,z),Y)).cut(
         Part.makeCone(rad+.6,rad,.6,V(0,y1,z),-Y))

def thigh():
    # Two 106 mm radius waist arcs and R22 boss with tangent R5 transitions.
    y=94.4
    def pt(x,z):return V(x,y,z)
    def arc(a,m,c):return Part.Arc(pt(*a),pt(*m),pt(*c)).toShape()
    edges=[arc((-22,0),(0,22),(22,0)),arc((22,0),(16,-35.25),(22,-70.5)),
           Part.makeLine(pt(22,-70.5),pt(-22,-70.5)),arc((-22,-70.5),(-16,-35.25),(-22,0))]
    outer=Part.Face(Part.Wire(edges)).extrude(Y*9)
    outer=outer.makeFillet(5,[e for e in outer.Edges if e.BoundBox.YLength>8 and abs(e.CenterOfMass.z)<.05])
    # Preserve the hip idler, lower stop and horn stack from Part 1.
    ear=cy(0,0,50.8,54.8,13)
    tab=b.rot_y(box(-6,6,50.8,54.8,10,21.6),140)
    span=b.make_arc_sector_y(0,0,50.8,96.,17.6,21.6,115.,165.,steps=18)
    link=fuse([outer,ear,tab,span]).cut(cy(0,0,50,105,2.15)).cut(cy(0,0,98.4,105,5.2))
    # Bonded transverse pad spans the actual FEM fixture, including both ears.
    # Round the re-entrant corner between the pad and the inboard face.
    foot=box(-20,20,60.2,103.4,-70.5,-64.5)
    # Explicit quarter-circle gusset avoids a fillet termination at the taper.
    gusset=box(-18,18,89.9,94.4,-64.5,-60).cut(
        Part.makeCylinder(4.5,38,V(-19,89.9,-60),V(1,0,0)))
    link=fuse([link,foot,gusset])
    # Opposed shallow reliefs. 4.6 web (3.75 under cable) and 3.5 minimum side flange.
    for floor,direction in [(96.6,-1),(101.2,1)]:
        link=link.cut(pocket_tool(25,floor,-59,-22,5,direction))
    channel=pocket_tool(8.4,100.35,-76,-10,4.15)
    return link.cut(channel).cut(pocket_tool(20,102.8,-71.7,-58.3,4.5))

def split_cheeks(cowl):
    # Split across local X, through both axial holes. Slide each cheek
    # sideways over the case and its captive mounting ears before bonding.
    minus=cowl.common(box(-30,0,50,110,-30,50))
    plus=cowl.common(box(0,30,50,110,-30,50))
    for half in (minus,plus):
        if not half.isValid() or len(half.Solids)!=1:
            raise ValueError('Invalid actuator shell half')
    if abs(minus.Volume+plus.Volume-cowl.Volume)>.001:
        raise ValueError('Split changed the clevis volume')
    return minus,plus

def clevis():
    ears=[]
    for a,d in [(60.2,64.3),(99.7,103.8)]:
        ear=fuse([cy(0,0,a,d,20),box(-20,20,a,d,0,44.5)])
        if a<70:ear=seat(ear,0,a,d,7,KNEE_FIT_MM)
        else:ear=seat(ear,0,a,d,7,.30)
        ears.append(ear)
    # Full-width tie above servo and a split collar enclosing both cheeks.
    strap=box(-20,20,64.3,99.7,33.9,44.5)
    case=fuse([cy(0,0,64.3,99.7,20.),box(-20,20,64.3,99.7,0,34.)])
    case=case.cut(box(-12.55,12.55,64.,100.,-11.6,35.)).cut(box(-16.6,16.6,66.,98.,23.,27.7))
    # No trapped crescent pieces above the servo.
    body=fuse([*ears,strap,case])
    # Recess for the fixed half of a concentric annular pickup.
    return body.cut(ring(102.3,104,9.9,14.8)).cut(box(-1.8,1.8,100.35,104,14,45))

def ring(a,d,r,R):
    return cy(0,0,a,d,R).cut(cy(0,0,a-.1,d+.1,r))

def elbow(r):
    # Axial feed into the outboard face, tangent quarter circle in YZ.
    a=V(0,161.4-WIRE_R,0)
    b=V(0,161.4,-WIRE_R)
    mid=V(0,a.y+WIRE_R/math.sqrt(2),-WIRE_R+WIRE_R/math.sqrt(2))
    edge=Part.Arc(a,mid,b).toShape()
    terminal=V(0,105.6,0)
    path=Part.Wire([Part.makeLine(terminal,a),edge,Part.makeLine(b,V(0,161.4,-94))])
    return path.makePipeShell([Part.Wire(Part.makeCircle(r,terminal,Y))],True,False)


def bolt_circle(z,r,n,phase=0):
    for i in range(n):
        a=math.radians(phase+i*360/n)
        yield r*math.sin(a),z+r*math.cos(a)

def fender():
    return arcwall(GUARD_R,cfg.GUARD_RADII[1],INNER_OUT,OUTER_IN,WHEEL_Z,A+GUARD_ENDS[0],A+GUARD_ENDS[1])

def fork():
    # Yoke straddles the driven wheel. Deep crosshead above the tire,
    # integral inner return around the idler on the back of the servo.
    inner=cy(0,0,IDLER_FACE,60.,15.5)
    rear=arcwall(22.5,32.,IDLER_FACE,111.,0,-109,-80)
    lug=round_y(-30,-4,IDLER_FACE,60.,-13,3,4)
    block=round_y(-24,24,103.9,OUTER_FACE,-40,23,8)
    left=round_y(-22,22,103.9,INNER_OUT,-135,-24,11)
    right=round_y(-22,22,OUTER_IN,OUTER_FACE,-135,-24,11)
    sh=fuse([left,right,block,inner,rear,lug])
    # Relieve the inboard return along the rear cliff sensor sightline.
    # Below Y=50.2-X/4 the return would mask the ray during handoff.
    relief=Part.makePolygon([V(x,y,-24) for x,y in
        [(-40,40),(0,40),(0,50.2),(-40,60.2),(-40,40)]])
    sh=sh.cut(Part.Face(relief).extrude(V(0,0,48)))
    roots=[e for e in sh.Edges if abs(e.CenterOfMass.z+40)<.01 and e.Length>25 and
           any(abs(e.CenterOfMass.y-v)<.01 for v in [INNER_OUT,OUTER_IN])]
    if roots:sh=sh.makeFillet(5.,roots)
    sh=sh.cut(cy(0,0,51,60.1,4.08))
    sh=sh.cut(cy(0,0,103.8,106.5,20.1)).cut(cy(0,0,106,164,5.4))
    # Radial load spreader, bolt shanks and access windows on a 34 mm PCD.
    for x,z in bolt_circle(0,17.,4,45):
        sh=sh.cut(cy(x,z,106,123,1.65))
    sh=seat(sh,WHEEL_Z,OUTER_IN,OUTER_FACE,11,HUB_FIT_MM)
    for x,z in bolt_circle(WHEEL_Z,16,4,45):
        sh=sh.cut(cy(x,z,151,164,1.55))
    # Midspan reliefs with a protected cable land on the outboard cheek.
    for a,d in [(108.9,113),(151,155.8)]:
        sh=sh.cut(round_y(-15,9,a,d,-93,-49,5))
    for x in (-10,10):
        sh=sh.cut(round_y(x-5.5,x+5.5,160.5,164,-93,-49,4.5))
    # Open radiused channel. A 13 mm bend tool sets the lead-in, with a
    # larger open lay-in pocket at the junction with the through-axis bore.
    sh=sh.cut(box(-1.8,1.8,159.95,164,-96,-10))
    turn=arcwall(11.25,14.75,-1.8,1.8,0,-1.,91.)
    turn.rotate(V(),V(0,0,1),90)
    turn.translate(V(0,148.4,-13.))
    return sh.cut(turn)

def cap():
    return cy(0,WHEEL_Z,144.7,150,35.8).cut(cy(0,WHEEL_Z,144,151,4.2))

def clip(x,z,y,w=5):
    # Snap-over retainer, recessed along the exposed face.
    return round_y(x-w,x+w,y,y+.65,z-2.2,z+2.2,1.5)

def local():
    h=cy(0,0,99.7,104,7).fuse(cy(0,0,103.9,106.5,20)).cut(cy(0,0,99,107,2.12))
    for x,z in bolt_circle(0,17,4,45):h=h.cut(cy(x,z,103.,107.,1.65))
    h=h.cut(ring(103.85,104.9,9.9,14.8))
    pin=fuse([cy(0,0,99.85,109.,2),cy(0,0,106.55,109,5.)])
    # Rotor pickup with a rigid radial trace and axial socket. Neither lead
    # flexes with knee angle. Insulation and individual poles are lumped.
    pickup=fuse([ring(103.85,104.9,10.,14.7),box(-1,1,104.4,105.4,-11,0),
                 cy(0,0,104.4,105.6,1.3)])
    h=h.cut(pickup)
    pin=pin.cut(pickup).cut(cy(0,0,105.6,110,1.3))
    idler=cy(0,0,IDLER_FACE,64.3,4).fuse(cy(0,0,IDLER_FACE-1.6,IDLER_FACE,6))
    stub=cy(0,WHEEL_Z,144.5,164,4).fuse(cy(0,WHEEL_Z,163.05,165,6.))
    ret=cy(0,WHEEL_Z,159.,163.,11).fuse(cy(0,WHEEL_Z,163.,165.,19.5)).cut(cy(0,WHEEL_Z,158,166,6.4))
    bolts=[]
    for x,z in bolt_circle(WHEEL_Z,16,4,45):
        ret=ret.cut(cy(x,z,162,166,1.55))
        head=cy(x,z,165.,166.6,2.65).cut(cy(x,z,165.7,167,1.15))
        bolts.append(cy(x,z,152.5,165.1,1.5).fuse(head))
    studs=[cy(x,z,103.9,122.9,1.5) for x,z in bolt_circle(0,17,4,45)]
    # Shoulder that extends the stator contact face without moving the rotor.
    flange=cy(0,WHEEL_Z,INNER_OUT,114.55,14)
    parts={'thigh_L':(thigh(),WHITE),
        'knee_pitch_L_servo_cowl':(clevis(),'charcoal_soft'),
        'knee_pitch_L_output_horn':(h,'horn_alum'),
        'knee_pitch_L_inner_pivot_pin':(idler,STEEL),
        'knee_pitch_L_linkage_pin':(pin,STEEL),
        'knee_pitch_L_idler_bearing':(cy(0,0,60.25,64.25,7).cut(cy(0,0,60,65,4)),STEEL),
        'knee_pitch_L_shield':(cy(0,0,163.,165.,10).cut(cy(0,0,162,166,5.4)), 'charcoal'),
        'shank_L':(fork(),WHITE),'wheel_L_fender':(fender(),'charcoal_soft'),
        'wheel_L_body':(cap(),WHITE),
        'wheel_L_axle':(stub,STEEL),
        'shank_L_bearing':(cy(0,WHEEL_Z,152.,159.,11).cut(cy(0,WHEEL_Z,151,160,4)),STEEL),
        'shank_L_retainer':(ret,'horn_alum'),
        'shank_L_fasteners':(Part.makeCompound(bolts+studs),STEEL),
        'thigh_L_collector':(b.trans(ring(102.3,103.85,10.,14.7),0,0,-115),'stator_copper'),
        'shank_L_collector':(pickup,'stator_copper'),
        'shank_L_wire':(elbow(1.15),'charcoal'),
        'thigh_L_wire':(b.cyl_z(0,101.6,-100.1,-14,1.15),'charcoal'),
        'thigh_L_clip':(clip(0,-65,102.8),'charcoal'),
        'shank_L_clip':(clip(0,-70,163,4.25),'charcoal'),
        'shank_L_stator_adapter':(flange,'horn_alum')}
    return parts

if __name__=='__main__':
    for n,(sh,c) in local().items():
        print(n,len(sh.Solids),sh.isValid(),round(sh.Volume,1),flush=True)
        if n in ('knee_pitch_L_servo_cowl','shank_L'):sh.exportStep(str(cfg.CACHE_ROOT/'fem'/('knee.step' if n.startswith('knee') else 'tibia.step')))

