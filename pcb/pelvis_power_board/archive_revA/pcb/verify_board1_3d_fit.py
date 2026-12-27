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
    # Plugged-in module on 8.5 mm receptacles, 2.54 mm male header spacers
    add('S3_PCB',box(7.55,19.23,12.635,70.29,44.63,14.235),'pcb_dark')
    add('S3_shield',box(45,22.93,14.235,63.8,40.93,17.55),'silver_metal')
    add('S3_antenna',box(63.8,22.93,14.235,70.29,40.93,15.1),'obsidian_solid')
    for i,y in enumerate([20.5,43.36]):add('S3_spacer_'+str(i),box(14.28,y-1.27,10.095,70.16,y+1.27,12.635),'charcoal')
    for i,y in enumerate([25.25,38.6]):add('USB_B_'+str(i),box(6.25,y-3.9,14.235,13.05,y+3.9,17.1),'silver_metal')
    add('IMU_SPI_module',box(37.6,25,5.7,47.6,35,7.1),'pcb_dark')
    add('IMU_package',box(41.3,28.5,7.1,43.8,31.5,8.1),'obsidian_solid')
    add('XT60_mate',box(4.1,.2,17.595,20.7,9.4,35.6),'amber_led')
    for n,y,Y in [('TRUNK',20.5,36.5),('DUMP',10,16.3),('HUB_L',4.2,29.1),('HUB_R',30.9,55.8)]:
        x,X={'TRUNK':(-.3,6.0),'DUMP':(10.5,20.5),'HUB_L':(78.23,84.58),'HUB_R':(78.2,84.55)}[n]
        add('mate_'+n,box(x,y,11.495,X,Y,25.5))
    for n,y in [('L',19),('R',41),('KICK',30)]:add('mate_STS_'+n,box(71.51,y-4.9,8.595,77.26,y+4.9,15.5))
    for i,x in enumerate([18,31.1,44.2,57.3]):add('mate_ToF_'+str(i),box(x-6.15,52,7.595,x+6.15,57.15,13.2))
    add('mate_CHG',box(1.4,10.9,7.595,8,16,13.2))
    # Conservative capacitor procurement heights above the library models
    for i,(x,y,d,z,h) in enumerate([(68.45,7,12.5,14.095,21.595),(70.1,54,10,11.595,21.595),(5.4,51,8,9.595,13.595)]):
        add('cap_height_'+str(i+1),Part.makeCylinder(d/2,h-z,V(x,-y,z)),'charcoal')
    usb={f'USB_access_{y}':box(-48,y-6,12,6.25,y+6,20) for y in (25.25,38.6)}
    items={k:(move(s,xyz),c) for k,(s,c) in items.items()}
    usb={k:move(s,xyz) for k,s in usb.items()}
    installed={k:s for k,(s,c) in items.items()}
    rows=sorted([round(-s.BoundBox.Center.y,4) for s in raw.Solids if 55<s.BoundBox.XLength<56 and s.BoundBox.YLength<3])
    assert rows==[20.5,43.36],rows
    # bottom envelope distance to the physical shell. Save internal clashes separately.
    bottom=min(bounds(s)[2] for s in installed.values())
    tail=bottom-205.5
    floor=base['pelvis'].common(Part.makeBox(120,90,30,V(-80,-45,180.5)))
    clearance=min(s.distToShape(floor)[0] for s in installed.values() if bounds(s)[2]<bottom+.001)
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
    access_internal=audit({n:s for n,s in installed.items() if n.startswith('mate_')},usb)
    inter=audit({n:s for n,s in installed.items() if n.startswith(('S3_','USB_'))},{n:s for n,s in installed.items() if not n.startswith(('S3_','USB_'))})
    poses={}
    fixed=[n for n in base if n.startswith('kickstand_') or n in ('pelvis','pelvis_pcb1_standoffs','battery_4s1p_lifepo4','drive_kickstand_pitch','pelvis_charge_port','pelvis_battery_door')]
    for i in [0,5]:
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
        print(mode,{n:r['mm3'] for n,r in clashes.items() if r['mm3']},access['pelvis'])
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
    report=dict(source_sha256=digest(OUT/'board1_pelvis.step'),cad_sha256=digest(dst),mounting_errors_mm=radial,origin_mm=list(xyz),tail_min_mm=clearance,lowest_z_mm=bottom,poses=poses,internal_module=inter,USB_internal=access_internal,devkit=dict(width_mm=25.4,length_mm=62.74,row_mm=22.86,coordinate_origin_xy_mm=[7.55,19.23]),integrity=integrity(),fit_pass=collisionfree and max(radial)<.05 and clearance>=1.5,notes=['Stock KiCad STEP components with proxy envelopes listed in board1_step_models.json.','Plug housings, capacitor height allowances and DevKit are review envelopes. No cables beyond frozen hip looms. USB access uses a 12 x 8 mm service sweep for each Micro-B socket.','The frozen hip model includes 6 mm protective sleeves on the 5.5 mm harness. No new pass-throughs cut.'])
    report['socket_rows_y_mm']=rows
    report['zero_overlap']=collisionfree
    report['physical_interference_free']=all(not entry['mm3'] for r in poses.values() for entry in r['physical'].values())
    report['USB_path_clear']=all(not entry['mm3'] for r in poses.values() for entry in r['USB_access'].values()) and all(not entry['mm3'] for entry in access_internal.values())
    assert ledger==report['integrity']
    (OUT/'board1_fit.json').write_text(json.dumps(report,indent=2))
    from cutaway import render
    render(base,items,report)
if __name__=='__main__':main()
