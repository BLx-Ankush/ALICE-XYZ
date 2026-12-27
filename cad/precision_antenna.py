from precision_motion import *
def verify():
    p=load()
    frames=bodies()
    poses=read(OUT/'pose_audit.json')
    scene=read(OUT/'scenes/fold_to_carry_pod/scene.json')
    import build_pass1b_arms as a
    pc=a.stance('fold_to_carry_pod')
    sol=a.ik.solve_stewart_ik(**pc['stewart'])
    head_T=matrix(sol['R'],sol['t']+np.array([0,0,pc['base']['hip_z']+36.05])-sol['R']@frames['head_plate']['origin'])
    data={}
    for side in 'LR':
        name='antenna_'+side
        b=frames['spring_'+side]
        axis=vec(b['joint'],'axis')
        pivot=b['origin']
        lower,higher=vec(b['joint'],'range')
        motion=[]
        moving=[name+'_spring','spring_'+side]
        # Sweep the actual rotor and illuminated tip in the head reference frame.
        for q in np.linspace(-.4,math.radians(69.),19):
            assert lower<=q<=higher
            M=around(pivot,axis,q)
            hits=[]
            for n in moving:
                s=p[n].copy()
                s.transformShape(App.Matrix(*M.ravel()),False)
                for k in frames['head_plate']['parts']:
                    t=p[k]
                    if not s.BoundBox.intersect(t.BoundBox):continue
                    vol=abs(s.common(t).Volume)
                    if vol>.001:hits.append([n,k,vol])
            tip=xform(M,ball(p['spring_'+side],4.6)[0])
            direction=unit(tip-pivot)
            motion.append(dict(angle_rad=q,tip_center_mm=tip.tolist(),direction=direction.tolist(),clashes=hits))
        tip=xform(head_T,np.array(motion[-1]['tip_center_mm']))
        file=OUT/scene['spring_'+side]['path']
        import Mesh
        mesh=Mesh.Mesh(str(file))
        top=mesh.BoundBox.ZMax
        err=abs(tip[2]+4.6-top)
        ok=(all(not r['clashes'] for r in motion) and motion[0]['direction'][0]>0 and motion[0]['direction'][2]>.98
            and motion[-1]['direction'][0]<-.99 and err<.1 and tip[2]+4.6<340)
        data[name]=dict(motion=motion,pin_axis=axis.tolist(),fold_tip_top_mm=tip[2]+4.6,fold_mesh_top_mm=top,tip_height_error_mm=err,passed=bool(ok))
        print(name,ok,tip,top,err,flush=True)
    write(DIR/'antenna_motion.json',dict(assembly=sha(FULL),sides=data,passed=all(v['passed'] for v in data.values()) and poses['fold_to_carry_pod']['balance']['height_mm']<340))
if __name__=='__main__':verify()
