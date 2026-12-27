from verify_all_3boards_3d_fit import *
def render(base,items,r,head,service):
    import vtk
    from PIL import Image,ImageDraw,ImageFont
    colors={'silver_metal':(.68,.75,.81),'charcoal_soft':(.18,.23,.3),'charcoal':(.14,.19,.24),'amber_led':(.99,.53,.08),'pin_brass':(.85,.64,.26),'pearl_rear':(.91,.93,.95),'pcb_dark':(.035,.44,.37),'obsidian_solid':(.12,.15,.18)}
    def panel(idx,sz,pos,scale,aim):
        ren=vtk.vtkRenderer();ren.SetBackground(.9,.935,.96)
        def show(s,color):
            if not s.Solids:return
            vs,fs=s.tessellate(.085)
            pts=vtk.vtkPoints();cells=vtk.vtkCellArray()
            for v in vs:pts.InsertNextPoint(v.x,v.y,v.z)
            for face in fs:cells.InsertNextCell(3,face)
            poly=vtk.vtkPolyData();poly.SetPoints(pts);poly.SetPolys(cells)
            norm=vtk.vtkPolyDataNormals();norm.SetInputData(poly);norm.SetFeatureAngle(35);norm.Update()
            m=vtk.vtkPolyDataMapper();m.SetInputData(norm.GetOutput())
            a=vtk.vtkActor();a.SetMapper(m)
            pr=a.GetProperty();pr.SetColor(*color);pr.SetAmbient(.27);pr.SetDiffuse(.73);pr.SetSpecular(.18);pr.SetSpecularPower(20)
            ren.AddActor(a)
        for n,(s,c) in items.items():
            if idx==1 and (not n.startswith(('STEP','FR4'))):continue
            if idx==2 and head and not (n.startswith(('Crown','touch')) or n=='removable_carrier'):continue
            hue=colors[c]
            if 'mate' in n:hue=(.92,.94,.97)
            if 'carrier' in n:hue=(.13,.38,.55)
            if 'spring' in n:hue=(1.,.45,.1)
            show(s,hue)
        if idx!=1 and head:
            if idx==0:
                for k in ['head_plate','head_imu','head_camera_seat_R','head_camera_seat_L','brow_rgb_L','brow_rgb_R','head_eye_L','head_eye_R']:
                    show(base[k],(.22,.34,.45) if 'eye' not in k else (.11,.75,.88))
                show(base['head'].common(box(-90,-80,390,80,90,403)),(.69,.77,.82))
                show(base['head_rear_cap'].common(box(-90,-80,390,80,90,403)),(.69,.77,.82))
                for side in 'LR':show(base['drive_antenna_'+side],(.26,.33,.4))
            show(base['head_touch_crown'],(.88,.49,.17))
            if idx==2:show(base['head'].common(box(-8,-35,489,-3,36,496)),(.71,.79,.86))
        if idx!=1 and not head:
            for side in 'LR':show(base['loom_arm_'+side].common(box(-15,-67,272,60,67,310)),(1,.43,.055))
            show(base['torso_pcb2_standoffs'],(.87,.62,.25))
            show(base['torso'].common(box(-23,-62,266,63,62,284 if idx==2 else 274.5)),(.68,.76,.84))
            show(base['waist_lidar_ld19'],(.1,.16,.24))
            if idx==2:show(service['J15_access'].common(box(-57,-48,270,10,4,300)),(.07,.63,.91))
        cam=ren.GetActiveCamera();cam.SetFocalPoint(*aim);cam.SetPosition(*[a+b for a,b in zip(aim,pos)])
        cam.SetViewUp(*((0,1,0) if idx==1 else (0,0,1)))
        cam.ParallelProjectionOn();cam.SetParallelScale(scale)
        ren.ResetCameraClippingRange()
        win=vtk.vtkRenderWindow();win.SetOffScreenRendering(1);win.SetSize(*sz);win.SetMultiSamples(8);win.AddRenderer(ren);win.Render()
        grab=vtk.vtkWindowToImageFilter();grab.SetInput(win);grab.ReadFrontBufferOff();grab.Update()
        w=vtk.vtkPNGWriter();w.SetInputConnection(grab.GetOutputPort());p=T/f'g2_panel{idx}.png';w.SetFileName(str(p));w.Write();win.Finalize()
        return Image.open(p).convert('RGB')
    im=Image.new('RGB',(2400,1480),'#f7f9fa')
    d=ImageDraw.Draw(im)
    def text(x,y,label,size,bold=False,c='#142d46'):
        d.text((x,y),label,font=ImageFont.truetype('C:/Windows/Fonts/'+('segoeuib' if bold else 'segoeui')+'.ttf',size),fill=c)

    title='HEAD SATELLITE HUB' if head else 'TORSO EXPRESSION + MANIPULATION'
    code='03' if head else '02'
    text(63,34,'ALICE    /    '+title,52,True)
    text(66,116,'GATE 2     /     REV B     /     BOARD '+code+'     /     INSTALLED STEP GEOMETRY     +     MATING ENVELOPES',25,True,'#00786b')
    text(1950,47,'FIT PASS' if r['fit_pass'] else 'FIT HOLD',44,True,'#00786b')
    if head:
        shots=[((105,-225,117),56,(0,0,443)),((0,0,200),17,(0,0,413)),((60,-200,36),14,(-9,0,485))]
        labels=['Head carrier with shell cut away','42 × 28 mm hub and camera anchor','Crown breakout and 15 mm contact']
        cap='Copper crown pad    /    Orange spring    /    Blue removable carrier    /    Cyan OLED eyes'
    else:
        shots=[((-110,-140,235),62,(20,0,283)),((0,0,200),53,(22,0,280)),((33,-240,75),31,(-4,-12,281))]
        labels=['Floor-mounted torso controller','Upper servo, audio and logic stages','Rear access with cover removed']
        cap='Orange shoulder sleeves    /    White plug envelopes    /    Blue USB service sweep in panel 03'
    for i,(sz,org) in enumerate([((1450,1010),(64,193)),((790,520),(1546,193)),((790,390),(1546,813))]):
        im.paste(panel(i,sz,*shots[i]),org)
    for i,(x,y) in enumerate([(64,1219),(1546,724),(1546,1219)]):
        text(x,y,'0'+str(i+1)+'    /    '+labels[i],30 if not i else 27,True)
    text(66,1285,cap,25)
    val=max(r['details'][str(int(code))]['mount_errors_mm'])
    v=max(d['board'+str(int(code))]['overlap_mm3'] for d in r['poses'].values())
    d.rectangle((64,1364,2336,1441),fill='#142d46')
    text(88,1378,f'Axis error   {val:.4f} mm          Overlap   {v:.3f} mm³          Standing   /   Fold to carry   /   Excited high lift          Virtual review only',30,True,'white')
    dest='board3_head' if head else 'board2_torso'
    im.save(OUT/(dest+'_3d_installed.png'))
    im.resize((1080,666)).save(T/(dest+'.png'))
if __name__=='__main__':
    p=get()
    b,h,svc,proof=prepare(p)
    r=read(OUT/'gate2_complete_fit.json')
    render(p,b,r,False,svc)
    # Frozen head render and exports are retained byte-for-byte.
