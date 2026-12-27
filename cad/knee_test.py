from precision_motion import *
from knee_service import route
def test():
 p=load()
 frames=bodies()
 for mode in ['fold_to_carry_pod','standing_neutral','stair_step_160mm','slope_horizon_level','forward_arm_grasp_250g','parked_0w_kickstand']:
    m=read(OUT/'scenes'/mode/'scene.json')
    for s,sg in [('L',1),('R',-1)]:
        if s=='R' and mode not in ('stair_step_160mm','slope_horizon_level'):continue
        H,K,W=[V(*xform(np.array(m[n]['transform']),frames[f]['origin'])) for n,f in [('pelvis','thigh_'+s),('thigh_'+s,'shank_'+s),('shank_'+s,'wheel_'+s+'_body')]]
        parts,r=route(H,K,W,sg)
        print(mode,s,r,[(o,vec,min(fitbox(a)[2],999)) for a,o,vec,_ in parts],flush=True)
        for a,o,v,_ in parts:
            for n,obj in p.items():
                if n.endswith(('_clip','_collector','_wire')):continue
                if not n.startswith(('pelvis','shank_'+s,'thigh_'+s,'hip_pitch_'+s,'knee_pitch_'+s,'wheel_'+s,'drive_hip_pitch_'+s,'drive_knee_pitch_'+s,'drive_wheel_'+s,'cliff_tof_','kickstand_')):continue
                sh=obj.copy()
                sh.transformShape(App.Matrix(*np.array(m[n]['transform']).ravel()),False)
                if not a.BoundBox.intersect(sh.BoundBox):continue
                vol=abs(sh.common(a).Volume)
                if vol>1e-8:print('hit',n,vol,flush=True)
if __name__=='__main__':test()
