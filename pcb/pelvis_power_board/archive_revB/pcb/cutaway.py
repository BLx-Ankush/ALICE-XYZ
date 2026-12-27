from frozen_board1 import *
def render(base,items,r):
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
            if idx==1 and n.startswith(('mate','lead')):continue
            show(s,colors[c] if n!='S3_PCB' else (.06,.19,.32))
        if idx==0:
            show(Part.makeBox(30,10.2,4.30,V(16.975,-5.1,212.45)),(.05,.54,.84))
        if idx!=1:
            show(base['battery_4s1p_lifepo4'],(.17,.24,.33))
            show(base['pelvis_pcb1_standoffs'],(.65,.7,.78))
            for side in 'LR':show(base['loom_hip_'+side],(.0,.72,.8))
            show(base['pelvis'].common(Part.makeBox(245,180,160,V(-125,-90,48))),(.76,.81,.85))
            if idx==2:
                show(base['pelvis'].common(Part.makeBox(148,12,1.9,V(-95,0,224))),(.94,.3,.18))
        cam=ren.GetActiveCamera();cam.SetFocalPoint(*aim);cam.SetPosition(*[a+b for a,b in zip(aim,pos)])
        cam.SetViewUp(*((0,1,0) if idx==1 else (0,0,1)))
        cam.ParallelProjectionOn();cam.SetParallelScale(scale)
        ren.ResetCameraClippingRange()
        win=vtk.vtkRenderWindow();win.SetOffScreenRendering(1);win.SetSize(*sz);win.SetMultiSamples(8);win.AddRenderer(ren);win.Render()
        grab=vtk.vtkWindowToImageFilter();grab.SetInput(win);grab.ReadFrontBufferOff();grab.Update()
        w=vtk.vtkPNGWriter();w.SetInputConnection(grab.GetOutputPort());p=CACHE/f'panel{idx}.png';w.SetFileName(str(p));w.Write();win.Finalize()
        return Image.open(p).convert('RGB')
    im=Image.new('RGB',(2400,1480),'#f7f9fa')
    d=ImageDraw.Draw(im)
    def text(x,y,label,size,bold=False,c='#142d46'):
        d.text((x,y),label,font=ImageFont.truetype('C:/Windows/Fonts/'+('segoeuib' if bold else 'segoeui')+'.ttf',size),fill=c)
    text(64,36,'ALICE    /    PELVIS POWER + LOCOMOTION',54,True)
    text(67,119,'GATE 2A    •    BOARD 01      /      FROZEN SHELL     +     POPULATED STEP     +     PLUG ENVELOPES',26,True,'#00786b')
    text(1970,56,'REV B   /   '+('FIT PASS' if r['fit_pass'] else 'FIT HOLD'),40,True,'#00786b' if r['fit_pass'] else '#bb381d')
    im.paste(panel(0,(1470,1020),(120,-190,173),59,(-24,0,213)),(64,200))
    im.paste(panel(1,(770,535),(0,0,200),36,(-24,0,215)),(1566,200))
    im.paste(panel(2,(770,382),(0,-200,12),30,(-24,0,210)),(1566,838))
    text(1568,750,'01    /    Direct WROOM and 11.6 V servo supply',29,True)
    text(1568,1234,f'02    /    Frozen lid section   /   {r["lid_margin_mm"]:.2f} mm top margin',27,True)
    text(65,1234,'03    /    Installed assembly with upper hull removed',34,True)
    text(66,1295,'Cyan hip looms    •    Blue service travel    •    White operational plugs    •    Gold battery lead',27)
    v=r['poses']['standing_neutral']['physical']['pelvis']['mm3']
    d.rectangle((64,1364,2336,1441),fill='#142d46')
    text(89,1378,f'M3 axis error     {max(r["mounting_errors_mm"]):.4f} mm            PCB deck gap     {r["tail_min_mm"]:.3f} mm            Shell overlap     {v:,.1f} mm³            Bench USB only',31,True,'white')
    im.save(OUT/'board1_pelvis_3d_installed.png')
