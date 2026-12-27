from frozen_board1 import *
import sys
def load_board():
    raw=Part.read(str(OUT/'board1_pelvis.step'))
    solids=raw.Solids
    sheet=max(solids,key=lambda s:s.Volume)
    print('STEP count',len(solids),bounds(raw),bounds(sheet))
    print('Largest component envelopes', [bounds(x) for x in sorted(solids,key=lambda s:-s.Volume)[1:4]])
    print('bottom',[(bounds(x)) for x in sorted(solids,key=lambda s:s.BoundBox.ZMin)[:3]])
    return raw,sheet
if 'inspect' in sys.argv:
    load_board()
    p=get()
    print([k for k in p if 'kick' in k or 'pelvis' in k])
    import build_pass1a_base_torso as torso
    print(torso.cfg.COLORS.keys())
    quit()
import build_pass1a_base_torso as torso
import build_pass1b_arms as arms
import release_loops as loops
def box(x,y,z,X,Y,Z):
    return Part.makeBox(X-x,Y-y,Z-z,V(x,-Y,z))
def solid_sum(shapes):
    if not shapes:return 0.
    # add only previously unoccupied portions of each interference
    done=[];v=0.
    for cut in shapes:
        for earlier in done:
            if cut.BoundBox.intersect(earlier.BoundBox):cut=cut.cut(earlier)
            if not cut.Solids:break
        if cut.Solids:done.append(cut);v+=sum(abs(s.Volume) for s in cut.Solids)
    return round(v,6)
def move(shape,offset):
    c=shape.copy();c.translate(offset);return c
def main():
    ledger=integrity()
    base=get()
    raw,fr=load_board()
    # KiCad STEP core starts at z=0. Align the finished underside (70 um Cu and 10 um mask).
    assert bounds(fr)==[-3.2,-63.2,0.0,88.2,3.2,1.44]
    raw=move(raw,V(0,0,.08))
    fr=max(raw.Solids,key=lambda sh:sh.Volume)
    bolt=[f.Surface.Center for f in fr.Faces if isinstance(f.Surface,Part.Cylinder) and abs(f.Surface.Radius-1.6)<.001]
    print('Board holes',bolt)
    interfaces=json.loads((OUT/'board1_frozen_interfaces.json').read_text())
    xyz=V(min(q[0] for q in interfaces['posts']),max(q[1] for q in interfaces['posts']),interfaces['parts']['pelvis_pcb_board1']['bounds'][2])
    radial=[min(math.hypot(q.x+xyz.x-x,q.y+xyz.y-y) for q in bolt) for x,y,z in interfaces['posts']]
    assert len(radial)==4 and max(radial)<.05
    # Local z origin on PCB bottom. Remove placeholder only from the new document.
    base.pop('pelvis_pcb_board1')
    items={'FR4':(fr,'pcb_dark')}
    for i,s in enumerate(sorted(raw.Solids,key=lambda s:-s.Volume)[1:]):
        x,y,z,X,Y,Z=bounds(s)
        key='charcoal_soft' if Z>4 else 'silver_metal'
        if z<0 and X-x<5 and Z>10:key='pin_brass'
        if Z>11 and X-x>10 and x<25:key='amber_led'
        items['STEP_%03d'%i]=(s,key)
    def add(n,s,col='pearl_rear'):items[n]=(s,col)
    # Mating envelopes start at header faces. All coordinates are board-local mm.
    for i,(y,n) in enumerate([(8.1,'L'),(51.9,'R')]):
        add('mate_leg_hub_'+n,box(80.8,y-6.72,1.8,92.5,y+6.72,9.05))
    from trunk_hardware import lug
    for x,n in [(55.5,'POS'),(48.5,'RTN')]:add('mate_TRUNK_'+n,lug(x,-42,-1),'silver_metal')
    add('mate_CAN',box(49.125,54.775,1.8,54.875,60.775,5.9))
    for x,half,n in [(63.85,4.22,'KICK')]:
        add('mate_'+n,box(x-half,49.38,1.8,x+half,61.08,9.05))
    for i,x in enumerate([11.6,21.2,30.8,40.4]):
        add('mate_TOF_'+str(i),box(x-3.45,55.475,1.9,x+3.45,59.675,4.75))
    for x,side in [(54.65,'L'),(63.75,'R')]:
        add('mate_HUB_IO_'+side,box(x-3.45,-1.555,1.9,x+3.45,2.645,4.75))
    add('mate_CHG',box(7.325,10.05,1.9,11.525,13.95,4.75))
    # Chassis resistor and clearance allocation for spreader and spring clip.
    add('chassis_base',box(96,21.85,-5.0,118,38.15,-4.6),'silver_metal')
    add('chassis_LTO150',box(96.5,21.95,-4.6,117.5,38.05,1.03),'charcoal_soft')
    add('chassis_clip',box(103,21.85,1.03,111,38.15,1.4),'silver_metal')
    for i,y in enumerate([24.92,35.08]):
        add('chassis_terminal_'+str(i),box(87,y-.85,-2.5,96.5,y+.85,-1.6),'pin_brass')
    stack=Part.makeCompound([sh for n,(sh,c) in items.items() if n.startswith('chassis_')])
    stack_h=stack.BoundBox.ZLength
    assert stack_h<=6.5
    stack.exportStep(str(OUT/'board1_braking_resistor.step'))
    # Parallel 16 AWG insulated direct exits routed rearward to the harness handoff.
    for idx,(x,y,Y) in enumerate([(10,4.72,4.72),(16,4.72,1.5),(12.2,17.2,17.2),(18.2,17.2,20.5)]):
        lead=Part.makeCylinder(1.45,x-6.5,V(6.5,-Y,5.75),V(1,0,0))
        if y!=Y:lead=lead.fuse(Part.makeCylinder(1.45,abs(Y-y),V(x,-max(y,Y),5.75),V(0,1,0)))
        lead=lead.fuse(Part.makeCylinder(1.45,2.31,V(x,-y,3.44)))
        add('lead_'+str(idx),lead,'amber_led' if idx%2 else 'charcoal')
    add('IMU_SPI_module',box(39.5,32.8,6.0,45.6,39.9,7.1),'pcb_dark')
    add('IMU_package',box(41.45,34.8,7.1,43.95,37.8,8.1),'obsidian_solid')
    # Full swept prism from separated through seated, plus cable ferrule.
    usb={'JST_GH_service':box(83.475,24.9,1.85,113.475,35.1,6.15)}
    top=max(bounds(sh)[5] for sh,c in items.values())-1.6
    items={k:(move(s,xyz),c) for k,(s,c) in items.items()}
    usb={k:move(s,xyz) for k,s in usb.items()}
    installed={k:s for k,(s,c) in items.items()}
    # bottom envelope distance to the physical shell. Save internal clashes separately.
    bottom=min(bounds(s)[2] for n,s in installed.items() if not n.startswith("chassis_"))
    tail=bottom-205.5
    plane=base['pelvis'].common(Part.makeLine(V(-50,0,203),V(-50,0,209)))
    assert abs(max(p.Point.z for p in plane.Vertexes)-205.5)<1e-5
    clearance=tail
    print('tail',bottom,tail,clearance)
    def audit(targets,sources):
        result={}
        for n,t in targets.items():
            cuts=[];hits={}
            for k,s in sources.items():
                if not s.BoundBox.intersect(t.BoundBox):continue
                q=s.common(t)
                v=sum(abs(a.Volume) for a in q.Solids)
                if v>1e-7:cuts.append(q);hits[k]=round(v,6)
            result[n]=dict(mm3=solid_sum(cuts),by_item_mm3=hits)
        return result
    access_internal=audit(installed,usb)
    extra={n:s for n,s in installed.items() if not n.startswith('STEP_') and n!='FR4'}
    inter=audit(extra,{n:s for n,s in installed.items() if n.startswith('STEP_') or n=='FR4'})
    for k,s in extra.items():
        for n,t in extra.items():
            if n>k and s.BoundBox.intersect(t.BoundBox):
                val=solid_sum([s.common(t)])
                if val:inter[k]['mm3']+=val;inter[k]['by_item_mm3'][n]=val
    print('internal',[(n,e) for n,e in inter.items() if e['mm3']], 'usb',[(n,e) for n,e in access_internal.items() if e['mm3']])
    poses={}
    fixed=[n for n in base if n.startswith('kickstand_') or n in ('pelvis','pelvis_pcb1_standoffs','battery_4s1p_lifepo4','drive_kickstand_pitch','pelvis_charge_port','pelvis_battery_door')]
    for i in ([0] if 'fast' in sys.argv else [0,5]):
        mode=arms.MODES[i]
        scene=json.loads((FROZEN/'scenes'/mode/'scene.json').read_text())
        shift=V(0,0,scene['pelvis']['transform'][2][3])
        obstacles={}
        for k in fixed:
            m=App.Matrix(*[float(x) for row in scene[k]['transform'] for x in row])
            sh=base[k].copy();sh.transformShape(m)
            obstacles[k]=sh
        if i:
            P,F,_,_=arms.kinematics(mode)
            b=arms.stance(mode)['base']
            for side,sg in [('L',1),('R',-1)]:
                n='loom_hip_'+side
                obstacles[n]=move(loops.make(math.radians(b['q_hip_'+side]),P,F,sg)[n],V(0,0,b['hip_z']-195))
        else:
            for n in ['loom_hip_L','loom_hip_R']:obstacles[n]=base[n]
        clashes=audit(obstacles,{n:move(s,shift) for n,s in installed.items()})
        access=audit(obstacles,{n:move(s,shift) for n,s in usb.items()})
        poses[mode]=dict(shift_mm=list(shift),physical=clashes,USB_access=access,looms={k:bounds(v) for k,v in obstacles.items() if 'loom' in k})
        print(mode,{n:r for n,r in clashes.items() if r['mm3']},{n:r for n,r in access.items() if r['mm3']})
    if 'fast' in sys.argv:return
    scene=json.loads((FROZEN/'scenes/standing_neutral/scene.json').read_text())
    parts={n:(s,scene[n]['color_key']) for n,s in base.items()}
    parts.update({'Board1_'+n:v for n,v in items.items()})
    dst=ROOT/'cad/ALICE_Gate2A_With_Board1.FCStd'
    if dst.exists():dst.chmod(0o666)
    tmp=CACHE/'ALICE_Gate2A_With_Board1.FCStd'
    torso.save_fcstd(tmp,'ALICE_Gate2A_With_Board1',parts)
    tmp.replace(dst)
    dst.chmod(0o444)
    print('saved',dst)
    collisionfree=all(not entry['mm3'] for r in poses.values() for g in ('physical','USB_access') for entry in r[g].values()) and all(not e['mm3'] for e in inter.values()) and all(not e["mm3"] for e in access_internal.values())
    report=dict(source_sha256=digest(OUT/'board1_pelvis.step'),cad_sha256=digest(dst),mounting_errors_mm=radial,origin_mm=list(xyz),tail_min_mm=clearance,lowest_z_mm=bottom,poses=poses,internal_module=inter,USB_internal=access_internal,module='ESP32-S3-WROOM-1-N8',max_above_top_mm=top,lid_margin_mm=11.8-top,assembly_only_USB=True,service_sweep_length_mm=30.0,integrity=integrity(),fit_pass=collisionfree and max(radial)<.05 and clearance>=1.5 and top<=9.5,notes=['Stock KiCad STEP components with proxy envelopes listed in board1_step_models.json.','Mated plugs and direct leads use interface envelopes. Service is horizontal during bench assembly only. Closed shell has a continuous 3 mm partition. The 2 ohm chassis stack is a space allocation. Thermal design, retention and cable runs beyond the handoffs remain unqualified.','The frozen hip model includes 6 mm protective sleeves on the 5.5 mm harness. No new pass-throughs cut.'])
    report['connector_height_mm']=max(bounds(sh)[5]-xyz.z-1.6 for n,sh in installed.items() if n.startswith('mate_'))
    report['chassis_dump']=dict(stack_height_mm=stack_h,floor_clearance_mm=xyz.z+bounds(stack)[2]-205.5,service_gap_mm=1.85-bounds(stack)[5],thermal_qualified=False)
    report['board_outline_mm']=[fr.BoundBox.XLength,fr.BoundBox.YLength]
    report['step_solid_count']=len(raw.Solids)
    report['service_note']='Open-lid assembly only. OTA or CAN updates after assembly require firmware support.'
    report['zero_overlap']=collisionfree
    report['physical_interference_free']=all(not entry['mm3'] for r in poses.values() for entry in r['physical'].values())
    report['USB_path_clear']=all(not entry['mm3'] for r in poses.values() for entry in r['USB_access'].values()) and all(not entry['mm3'] for entry in access_internal.values())
    assert ledger==report['integrity']
    (OUT/'board1_fit.json').write_text(json.dumps(report,indent=2))
    from cutaway import render
    render(base,items,report)
if __name__=='__main__':main()
