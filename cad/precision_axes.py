from precision_motion import *
def axes(p):
    frames=bodies()
    data={}
    def measure(label,center,axis,items):
        u=unit(np.array(axis))
        c=np.array(center)
        rows=[]
        for k,r in items:
            surfaces=cyl(p[k],r)
            vals=[]
            for surf in surfaces:
                x=np.array(surf.Center)
                a=np.array(surf.Axis)
                vals.append(dict(name=k,radius=r,offset_mm=np.linalg.norm(np.cross(x-c,u)),angle_deg=acute(u,a),
                    origin=list(x),axis=list(a)))
            if not vals:
                print('missing',label,k,r,flush=True)
                rows.append(dict(name=k,radius=r,missing=True))
            else:
                vals.sort(key=lambda x:x['offset_mm']+x['angle_deg'])
                rows.extend(vals[:2 if r==2.18 or (r==1.12 and k.endswith('_horn')) else 1])
        ok=all(b.get('offset_mm',100)<=.02 and b.get('angle_deg',90)<=.05 for b in rows)
        data[label]=dict(datum_mm=c.tolist(),axis=u.tolist(),surfaces=rows,passed=ok)
        if not ok:print('failed',label,[(x['name'],x.get('offset_mm'),x.get('angle_deg')) for x in rows],flush=True)
    def joint(name,items):
        b=next(x for x in frames.values() if x['joint'] is not None and x['joint'].get('name')==name)
        measure(name,b['origin'],vec(b['joint'],'axis'),items)
    k='kickstand_pitch'
    joint(k,[('drive_'+k,6.2),(k+'_horn',2.15),(k+'_linkage_pin',2.),('kickstand_inner_pivot_pin',2.),(k+'_kickstand',2.15)])
    for s in 'LR':
        t='thigh_'+s
        sh='shank_'+s
        h='hip_pitch_'+s
        k='knee_pitch_'+s
        w='wheel_'+s
        joint(h,[('drive_'+h,6.2),(h+'_output_horn',2.15),(h+'_linkage_pin',2.),(h+'_inner_pivot_pin',2.),(t,2.15)])
        joint(k,[('drive_'+k,6.2),(k+'_output_horn',2.12),(k+'_linkage_pin',2.),(k+'_inner_pivot_pin',4.),(k+'_idler_bearing',7.),(k+'_servo_cowl',7.04),(sh,4.08)])
        joint(w,[(w+'_axle',4.),(w+'_hub',36.),('drive_'+w,29.),(sh+'_bearing',11.),(sh,11.05)])
        for f,link in [('shoulder_pitch_','shoulder_'),('shoulder_roll_','upper_arm_'),('elbow_pitch_','forearm_')]:
            k=f+s
            joint(k,[(k+'_horn',2.12),(k+'_linkage_pin',2.),(k+'_pivot_pin',2.),(link+s,2.18)])
        k='gripper_'+s
        c=cyl(p[k+'_horn'],1.6)[0]
        measure(k+'_pinion',c.Center,c.Axis,[(k+'_horn',1.6),(k+'_linkage_pin',1.5),(k+'_coupler',1.65),(k+'_pivot_pin',3.)])
        for i in [1,2]:
            f='finger_'+s+'_'+str(i)
            c=cyl(p[f+'_pin'],2.45)[0]
            measure(k+'_guide'+str(i),c.Center,c.Axis,[(f+'_pin',2.45),(f,2.62),('grasp_'+s,2.6)])
        k='antenna_'+s
        b=frames['spring_'+s]
        measure(k+'_mount',b['origin'],[0,0,1],[('drive_'+k,1.75),(k+'_horn',4.65),('head',4.2)])
        joint(k,[(k+'_horn',1.12),(k+'_linkage_pin',1.),(k+'_spring',1.12)])
        assert len(data[k]['surfaces'])==4 and b['joint'].get('type')=='hinge'
        assert not ball(p[k+'_spring'],1.45)
    heim={}
    for i in range(1,7):
        k='stewart_'+str(i)
        joint(k,[('drive_'+k,4.25),('drive_'+k,3.02),(k+'_horn',2.9),(k+'_horn',4.)])
        flutes=cyl(p[k+'_horn'],.155)
        centers=set()
        for c in flutes:
            u=np.array(data[k]['axis'])
            d=np.array(c.Center)-data[k]['datum_mm']
            assert acute(u,np.array(c.Axis))<.05
            centers.add(tuple((d-u*(u@d)).round(6)))
        data[k]['spline_teeth']=len(centers)
        assert len(centers)==25 and all(abs(np.linalg.norm(r)-2.94)<1e-4 for r in centers)
        data[k]['passed'] &= all(v['offset_mm']<.02 and v['angle_deg']<.05 for v in data[k]['surfaces'])
        for side in ['base','head']:
            name=k+'_ball_'+side
            c=ball(p[name],2.5)[0]
            error=min(np.linalg.norm(x-c) for x in ball(p[k+'_tie_rod'],2.65))
            heim[name]=dict(center_mm=c.tolist(),spherical_error_mm=error,
                neutral_angle_deg=acute(closest_axis(p[name],1.25,c),closest_axis(p[k+'_tie_rod'],3.6,c)))
            pin=k+('_linkage_pin' if side=='base' else '_upper_stud')
            measure(name,c,closest_axis(p[name],1.25,c),[(name,1.25),(pin,1.25),(k+'_nut_'+side,1.25)])
    rows=[v for d in data.values() if isinstance(d,dict) for v in d['surfaces'] if 'offset_mm' in v]
    result=dict(assembly=sha(FULL),interfaces=data,heim=heim,max_offset_mm=max(v['offset_mm'] for v in rows),
        max_angle_deg=max(v['angle_deg'] for v in rows),max_heim_error_mm=max(v['spherical_error_mm'] for v in heim.values()),
        limitations=[k for k,d in data.items() if not d['passed']],
        scope='The diameter and 25 indexed lands are measured. Tooth flank form, preload and purchased actuator internals require vendor validation. Gripper pinions and translational guides are audited separately.',
        measured_pass=all(d['passed'] if isinstance(d,dict) else d is not None and d<=.02 for d in data.values()) and all(d['spherical_error_mm']<=.02 and d['neutral_angle_deg']<=26 for d in heim.values()))
    print('clevis axes',[data['antenna_'+s]['axis'] for s in 'LR'],flush=True)
    write(DIR/'axes.json',result)
if __name__=='__main__':axes(load())
