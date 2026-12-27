"""Inspection plates generated with the actual neutral CAD meshes and pose transforms."""
from render_gate1 import *
import hashlib
DIR=OUT/'precision_audit'
TMP=OUT.parents[2]/'.cache/precision'
w,h=1500,1110
slugs=['front','rear','sagittal','leg','bearing','park','arm','payload','stewart','head','service','carry']
titles=['Front three-quarter','Rear three-quarter','Sagittal section','Hip, knee and fork','Outboard wheel support',
        'Belly kickstand','Shoulder and elbow','Two-finger grasp','Stewart neck','Head cutaway','Rear service access','Fold to carry']
captions=['Standing neutral   /   23 actuators','Rear casing   /   hub drives','Battery · Board 1 · LiDAR · Board 2 · rear trunk',
          'Left leg   /   solid M4 pin and protected loop','Retainer removed   /   7 mm fender gap',
          'Deployed at left   /   tucked at right','Clevis pivots   /   cosmetic caps removed','250 g test cylinder   /   opposed racks',
          '25T output hubs   /   12 spherical interfaces','Stereo · OLEDs · touch pad · M2 clevises',
          'Shell lifted away   /   carry arch and charge port','Carry envelope   /   transport pose']
def paint(d,xy,s,size,ink='#142d46',bold=False):
    d.text(xy,s,font=ImageFont.truetype('C:/Windows/Fonts/'+('segoeuib.ttf' if bold else 'segoeui.ttf'),size),fill=ink)
def scene(i):return json.loads((OUT/'scenes'/MODES[i]/'scene.json').read_text())
def viewplate(i,m,aim,offset,scale,keep=lambda n:True,size=(w,h),suffix=''):
    name=slugs[i]+suffix
    data={n:a for n,a in scene(m).items() if keep(n)}
    folder=TMP/'atlas'/name
    folder.mkdir(exist_ok=True,parents=True)
    for n,v in data.items():
        v['path']=str(OUT/v['path'])
        if n=='head_visor':v['rgba'][3]=.30
        if n.startswith('loom_arm'):v['rgba']=[.92,.26,.03,1]
        if n.startswith('loom_hip'):v['rgba']=[.04,.67,.66,1]
        if n.startswith('antenna') and n.endswith('pin'):v['rgba']=[.97,.44,.055,1]
        if suffix.startswith('bus') and 'pcb_board' in n:v['rgba']=[.045,.57,.43,1]
        if suffix=='detail' and n.startswith('stewart_'):v['rgba']=[.95,.63,.16,1]
        if suffix=='detail' and n.endswith('_spring'):v['rgba']=[.06,.53,.64,1]
        if i==3 and n.endswith('_wire'):v['rgba']=[.97,.44,.055,1]
        if i==3 and n.endswith('_clip'):v['rgba']=[.025,.45,.59,1]
        if i in (2,8,9,10):
            if 'pcb_' in n:v['rgba']=[.035,.64,.49,1]
            if n.startswith(('battery','head_touch','stewart_umbilical','carry_arch')):v['rgba']=[.94,.50,.08,1]
            if n.startswith(('waist_lidar','torso_waist_aero','brow_rgb','pelvis_charge','stewart_') ) and n!='stewart_umbilical' and ('stewart' not in n or 'ball' in n):v['rgba']=[0,.52,.79,1]
            if n.startswith('head_eye'):v['rgba']=[.02,.77,.89,1]
    (folder/'scene.json').write_text(json.dumps(data))
    actors=load_stl_actors(folder)
    for n,a in zip(sorted(data),actors):
        if i==2 or (i==9 and n in ('head','head_rear_cap')):
            plane=vtk.vtkPlane()
            plane.SetOrigin(0,0,0)
            plane.SetNormal(0,1,0) if i==2 else plane.SetNormal(-1,0,0)
            a.GetMapper().AddClippingPlane(plane)
    path=folder/'plate.png'
    render_view(folder,path,tuple(np.add(aim,offset)),tuple(aim),size,True,scale,False,stage(m) if i in [0,1,11] else [])
    load_stl_actors.cache_clear()
    return Image.open(path).convert('RGB')
def make(i):
    def v(*args,**kw):return viewplate(i,*args,**kw)
    if i in (0,1):img=v(0,(-25,0,258),[(948,-520,243),(-941,490,271)][i],298)
    if i==2:img=v(0,(-6,0,253),(0,-850,0),111,lambda n:n.startswith(('pelvis','battery','torso','waist','mic_','stewart_umbilical','drive_stewart','carry_')))
    if i in [3,4]:
        def leg(n):return n.startswith(('thigh_L','hip_pitch_L','drive_hip_pitch_L','knee_pitch_L','drive_knee_pitch_L','shank_L','wheel_L','drive_wheel_L'))
        if i==3:img=v(0,(-58,108,112),(220,-635,145),134,leg)
        else:img=v(0,(-11,145,66),(170,550,172),76,lambda n:leg(n) and not n.endswith(('_retainer','_fasteners','_axle')))
    if i==5:
        img=Image.new('RGB',(w,h),'#ffffff')
        for col,m in enumerate((1,0)):
            keep=lambda n:n.startswith(('kickstand','drive_kickstand','parking_stand','pelvis','cliff_','battery','torso_waist'))
            tile=v(m,[(58,0,95),(8,0,171)][col],(255,-720,-210),[183,181][col],keep,(w//2-3,h),str(col))
            img.paste(tile,(col*(w//2+3),0))
    if i==6:img=v(0,(-67,129,365),(128,580,205),84,lambda n:'_L' in n and n.startswith(('drive_shoulder','drive_elbow','shoulder','elbow','upper_arm','forearm')) and not n.endswith('_cap'))
    if i==7:
        r=vtk.vtkSTLReader()
        r.SetFileName(str(OUT/scene(3)['test_payload_250g']['path']))
        r.Update()
        img=v(3,np.array(r.GetOutput().GetCenter())+[-21,0,-18],(95,330,510),78)
    if i==8:img=v(0,(0,0,363),(550,-286,107),58,lambda n:n.startswith(('head_plate','drive_stewart','stewart_','torso_collar')))
    if i==9:img=v(0,(0,0,460),(680,-122,240),78,lambda n:n.startswith(('head','antenna','brow_','spring_','drive_antenna')) and n!='head_visor')
    if i==10:img=v(0,(-55,0,265),(-620,265,147),96,lambda n:n.startswith(('torso','waist','pelvis','carry_','mic_','drive_stewart','battery')) and n!='torso_rear_service_shell')
    if i==11:
        z=json.loads((OUT/'pose_audit.json').read_text())[MODES[5]]['balance']['height_mm']
        captions[i]=f'{z:.2f} mm envelope   /   transport pose'
        img=v(5,(-25,0,170),(825,-720,288),208)
    if i in (8,9):
        if i==8:
            detail=v(0,(27.20,24.49,345.55),(480,750,370),5.6,lambda n:n in ('drive_stewart_1','stewart_1_horn'),(840,670),'detail')
            text='Ø5.8 mm   /   25T'
        else:
            detail=v(0,(-4,32,498.7),(520,550,290),5.8,lambda n:'antenna_L' in n,(840,670),'detail')
            text='M2   /   6° tilt'
        detail.save(DIR/(slugs[i]+'_pivot.png'))
        detail.thumbnail((420,335))
        d=ImageDraw.Draw(img)
        d.rectangle((1054,679,1486,1095),fill='#132d44')
        img.paste(detail,(1060,685))
        paint(d,(1072,1026),text,36,'white',True)
    page=Image.new('RGB',(w,h+148),'#fbfcfe')
    page.paste(img,(0,0))
    d=ImageDraw.Draw(page)
    d.rectangle((0,h,105,h+148),fill='#0a5369')
    paint(d,(20,h+33),f'{i+1:02}',54,'white',True)
    paint(d,(142,h+7),titles[i],49,bold=True)
    paint(d,(144,h+77),captions[i],34,'#375269')
    page.save(DIR/f'{i+1:02}_{slugs[i]}.png')
    print(i,titles[i],flush=True)
def sheet():
    gutter=25
    H=h+148
    W=w*4+gutter*5
    page=Image.new('RGB',(W,H*3+gutter*4+200),'#142d46')
    d=ImageDraw.Draw(page)
    paint(d,(34,29),'ALICE    /    MECHANICAL INSPECTION',80,'#ffffff',True)
    paint(d,(38,128),'GATE 01     •     23 DOF     /     ASSEMBLY AND INTERFACES',38,'#93d9e7')
    paint(d,(W-1280,77),'DESIGN REVIEW      /      CAD GEOMETRY',52,'#93d9e7',True)
    for i,n in enumerate(slugs):
        page.paste(Image.open(DIR/f'{i+1:02}_{n}.png'),(gutter+i%4*(w+gutter),200+gutter+i//4*(H+gutter)))
    page.save(OUT/'alice_12panel_precision_atlas.png')
    page.thumbnail((1620,1300))
    page.save(TMP/'preview.png')
if __name__=='__main__':
    for i in (map(int,sys.argv[1:]) if len(sys.argv)>1 else range(12)):make(i)
    sheet()
