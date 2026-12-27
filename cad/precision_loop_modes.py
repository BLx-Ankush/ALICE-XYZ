"""Screen thinner-sleeve trial in the six reference poses, relative to pelvis."""
from precision_loop_flex import *
def modes():
    p=load()
    frames=bodies()
    results={}
    for mode in ['standing_neutral','fold_to_carry_pod','forward_arm_grasp_250g','parked_0w_kickstand','stair_step_160mm','slope_horizon_level']:
        m=read(OUT/'scenes'/mode/'scene.json')
        inv=np.linalg.inv(m['pelvis']['transform'])
        checks={}
        for s,sg in [('L',1),('R',-1)]:
            h,k,w=[frames[f]['origin'] for f in ('thigh_'+s,'shank_'+s,'wheel_'+s+'_body')]
            H=inv@m['thigh_'+s]['transform']
            K=inv@m['shank_'+s]['transform']
            trial=geometry(h,xform(H,k),xform(K,w),sg)
            if trial is None:
                checks[s]=dict(error='No admissible arc for the 368 mm length.')
                continue
            wire,r,rmin=trial
            obs={}
            for n,obj in p.items():
                if not n.startswith(('pelvis','shank_'+s,'thigh_'+s,'hip_pitch_'+s,'knee_pitch_'+s,'wheel_'+s,'drive_hip_pitch_'+s,'drive_knee_pitch_'+s,'drive_wheel_'+s,'cliff_tof_','kickstand_')):continue
                a=obj.copy()
                a.transformShape(App.Matrix(*(inv@m[n]['transform']).ravel()),False)
                if lower(box(a),box(wire))>3.5:continue
                d=wire.distToShape(a)[0]
                if d<3.2:obs[n]=d
            world=wire.copy()
            world.transformShape(App.Matrix(*np.array(m['pelvis']['transform']).ravel()),False)
            checks[s]=dict(min_bend_mm=rmin,ground_mm=fitbox(world)[2]-3.2,length_mm=wire.Length,violations_mm=obs)
        print(mode,checks,flush=True)
        results[mode]=checks
        write(DIR/'loop_modes.json',dict(assembly=sha(FULL),id_mm=5.,od_mm=6.4,modes=results,scope='Unattached routing trial. Only leg, stand and pelvis packaging checked. No connectors, strain relief, optical mask or cable life qualification.'))
if __name__=='__main__':modes()
