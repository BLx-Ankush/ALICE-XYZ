"""VTK review images generated from the audited pose manifests."""
import sys, math, json
from render_pass1b_head import render_view,load_stl_actors,Image,ImageFont,ImageDraw,Path,vtk
import numpy as np
OUT=Path(__file__).resolve().parent/'exports/gate1_final'
CACHE=OUT.parents[2]/'.cache/gate1'
MODES=('standing_neutral','parked_0w_kickstand','slope_horizon_level','forward_arm_grasp_250g','stair_step_160mm','fold_to_carry_pod')
labels=['Standing','0-W parked','Slope leveling','250 g handoff','160 mm stair','Fold to carry']
cameras=[(820,-650,480),(490,-930,365),(900,-270,365),(440,910,510),
         (320,-990,445),(800,-720,458)]
targets=[(-25,0,258),(-21,0,228),(0,0,272),(-7,0,250),(-25,0,298),(-25,0,170)]
scales=[303,279,365,315,350,241]

def plate(center,dims,tilt=0.,roll=0.):
    cube=vtk.vtkCubeSource()
    cube.SetXLength(dims[0])
    cube.SetYLength(dims[1])
    cube.SetZLength(dims[2])
    mapper=vtk.vtkPolyDataMapper()
    mapper.SetInputConnection(cube.GetOutputPort())
    actor=vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.SetPosition(*center)
    actor.RotateY(tilt)
    actor.RotateX(roll)
    prop=actor.GetProperty()
    prop.SetColor(.68,.74,.81)
    prop.SetAmbient(.43)
    prop.SetDiffuse(.51)
    return actor

def shadow(x,y,z,rx,ry,alpha):
    from vtk.util.numpy_support import vtk_to_numpy,numpy_to_vtk
    plane=vtk.vtkPlaneSource()
    plane.SetOrigin(x-3*rx,y-3*ry,z)
    plane.SetPoint1(x+3*rx,y-3*ry,z)
    plane.SetPoint2(x-3*rx,y+3*ry,z)
    plane.SetResolution(120,120)
    plane.Update()
    mesh=plane.GetOutput()
    a=vtk_to_numpy(mesh.GetPoints().GetData())
    depth=((a[:,0]-x)/rx)**2+((a[:,1]-y)/ry)**2
    colors=np.zeros((len(a),4),dtype=np.uint8)
    colors[:,:3]=[34,49,72]
    colors[:,3]=alpha*np.exp(-depth)
    mesh.GetPointData().SetScalars(numpy_to_vtk(colors,deep=True))
    mapper=vtk.vtkPolyDataMapper()
    mapper.SetInputData(mesh)
    mapper.SetColorModeToDirectScalars()
    actor=vtk.vtkActor()
    actor.SetMapper(mapper)
    actor.GetProperty().LightingOff()
    return actor

def stage(i):
    if i==4:
        return [plate((130,0,75),(260,397,170)),plate((-130,0,-5),(260,397,10))]
    if i==2:
        return [plate((-39.5,0,9.2),(471,439,10),12,math.degrees(math.atan(100/263)))]
    axle=-56 if i==1 else 0
    actors=[shadow(-15,0,-.8,150,177,67 if i==5 else 44)]
    for y in [-131.5,131.5]:
        actors.extend([shadow(axle,y,-.45,47,32,83),shadow(axle,y,-.12,18,17,165)])
    if i==1:actors.append(shadow(131,0,-.1,22,44,122))
    return actors

def view(i,path,cam=None,target=None,size=(1056,990),scale=None,ground=True):
    folder=OUT/'scenes'/MODES[i]
    render_view(folder,path,cam or cameras[i],target or targets[i],size,True,scale or scales[i],
                False,stage(i) if ground else [])
    print('rendered',path.name,flush=True)

def hero():
    view(0,OUT/'alice_full_hero_front.png',(948,-520,501),size=(1816,1900),scale=315)
    view(0,OUT/'alice_full_hero_rear.png',(-941,490,529),size=(1816,1900),scale=315)

def leg():
    data=json.loads((OUT/'scenes'/MODES[0]/'scene.json').read_text())
    parts={n:v for n,v in data.items() if n.startswith(('thigh_L','hip_pitch_L','drive_hip_pitch_L',
           'knee_pitch_L','drive_knee_pitch_L','shank_L','wheel_L','drive_wheel_L'))}
    def detail(name,visible,aim,offset,span,size=(900,600)):
        folder=OUT/'scenes'/name
        folder.mkdir(exist_ok=True)
        (folder/'scene.json').write_text(json.dumps(visible,indent=2))
        path=CACHE/(name+'.png')
        render_view(folder,path,tuple(np.add(aim,offset)),aim,size,True,span,False)
        load_stl_actors.cache_clear()
        return Image.open(path).convert('RGB')
    main=detail('fork_assembly',parts,(-51,109,112),(-270,640,235),138,(1120,1300))
    knee={n:v for n,v in parts.items() if n.startswith(('thigh','knee','drive_knee'))
          and not n.endswith(('_inner_pivot_pin','_shield','_wire','_collector','_clip'))}
    joint=detail('knee_idler',knee,(-89,77,132),(210,-430,156),41)
    outer={n:v for n,v in parts.items() if not n.endswith(('_retainer','_fasteners','_axle'))}
    hub=detail('wheel_bearing',outer,(0,154,55),(117,540,188),38)
    wheel=detail('straddle_fork',{n:v for n,v in parts.items() if not n.startswith(('thigh','hip_pitch','drive_hip'))},
                 (-45,119,87),(530,88,376),123,(1660,1540))
    wheel.save(OUT/'alice_straddle_fork.png')
    wheel.resize((664,616),Image.Resampling.LANCZOS).save(CACHE/'straddle_preview.png')
    page=Image.new('RGB',(2136,1576),'#F3F6F9')
    pen=ImageDraw.Draw(page)
    def caption(x,y,line,pt,bold=False,ink='#192F46'):
        pen.text((x,y),line,font=ImageFont.truetype('segoeuib.ttf' if bold else 'segoeui.ttf',pt),fill=ink)
    caption(40,25,'ALICE    /    Left leg assembly',52,True)
    caption(1670,48,'GATE 1     •     MECHANICS',28,True,'#416582')
    for x,y,img,title,sub in [
        (40,118,main,'01    Double-shear fork','115 mm links    /    110 mm tire    /    7 mm guard clearance'),
        (1196,118,joint,'02    Knee clevis and passive idler','Inboard view with fork and pivot pin removed'),
        (1196,846,hub,'03    Outboard axle bearing','Retainer, axle and fasteners removed')]:
        page.paste(img,(x,y))
        top=y+img.height
        pen.rectangle((x,top,x+img.width-1,top+108),fill='#172839')
        caption(x+23,top+9,title,34,True,'white')
        caption(x+24,top+57,sub,26,False,'#BFD5E6')
    page.save(OUT/'alice_left_leg_closeup.png')
    page.resize((1068,788),Image.Resampling.LANCZOS).save(CACHE/'fork_preview.png')
    print('rendered left leg',flush=True)

def macro():
    data=json.loads((OUT/'scenes'/MODES[3]/'scene.json').read_text())
    # Center on the actual pair of racks and pads in the leaned pose.
    reader=vtk.vtkSTLReader()
    reader.SetFileName(str(OUT/data['test_payload_250g']['path']))
    reader.Update()
    center=np.asarray(reader.GetOutput().GetCenter())
    focus=center+[-21,0,-18]
    view(3,OUT/'alice_gripper_closeup.png',tuple(focus+[95,330,510]),tuple(focus),
         size=(1900,1380),scale=78,ground=False)

def sheet():
    d=json.loads((OUT/'pose_audit.json').read_text())
    details=['23 actuated coordinates',
             'Support margin %.1f mm'%d[MODES[1]]['balance']['margin_mm'],
             '12° body pitch',
             '%.2f° counter-lean'%abs(d[MODES[3]]['balance']['pitch_deg']),
             'Split wheel elevations',
             '%.2f mm overall height'%d[MODES[5]]['balance']['height_mm']]
    out=Image.new('RGB',(2416,1860),'#F2F4F7')
    pen=ImageDraw.Draw(out)
    dark='#172839'
    def label(x,y,s,pt,bold=False,color=dark):
        font=ImageFont.truetype('segoeuib.ttf' if bold else 'segoeui.ttf',pt)
        pen.text((x,y),s,font=font,fill=color)
    label(46,22,'ALICE',54,True)
    label(226,35,'Six life modes',38)
    label(1930,46,'GATE 1    /    CAD REVIEW',28,True,'#36637E')
    for i in range(6):
        tile=CACHE/(MODES[i]+'.png')
        if not tile.is_file() or tile.stat().st_mtime<(OUT/'scenes'/MODES[i]/'scene.json').stat().st_mtime:
            view(i,tile)
            load_stl_actors.cache_clear()
        x=44+780*(i%3)
        y=124+841*(i//3)
        with Image.open(tile) as im:
            out.paste(im.resize((768,720),Image.Resampling.LANCZOS),(x,y))
        pen.rectangle((x,y+720,x+767,y+822),fill=dark)
        label(x+22,y+729,'0%d'%(i+1),32,True,'#70D3FC')
        label(x+94,y+728,labels[i],32,True,'white')
        label(x+94,y+771,details[i],25,False,'#C3D0DB')
    out.save(OUT/'alice_6_life_modes_sheet.png')
    out.resize((1208,930)).save(CACHE/'sheet_preview.png')

if __name__=='__main__':
    args=sys.argv[1:] or ['hero','leg','macro','sheet']
    for arg in args:
        if arg=='hero':hero()
        elif arg=='leg':leg()
        elif arg=='macro':macro()
        elif arg=='sheet':sheet()
        else:
            i=int(arg)
            view(i,CACHE/(MODES[i]+'.png'))
        load_stl_actors.cache_clear()
