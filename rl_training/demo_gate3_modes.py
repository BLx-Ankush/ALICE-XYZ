"""Five live Gate 3 controllers. Run as a module from the repository root."""
import argparse, hashlib, json, time
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np
from .envs import AliceLocomotionBalanceEnv as Balance, AliceWholeBodyArmGraspEnv as Arm
from .envs import AliceStewartGazeStabilizerEnv as Gaze
from .envs.baselines import balance, level, lift
from .envs.fold import FoldController, load_model, envelope, XML, ROOT

MODES = ["Standing balance", "0 W park / virtual detents", "250 g lift + hip counter-lean",
         "Stewart gaze circle + antenna wiggle", "Carry pod / virtual grip"]
OUT = ROOT/'firmware/exports/mode_results.json'

def park(m):
    # Unpowered hold assumes passive transmission detents at the deployed key.
    root = ET.parse(XML).getroot()
    root.remove(root.find('asset'))
    for body in root.iter('body'):
        for g in body.findall("geom[@type='mesh']"):
            body.remove(g)
    key = m.key('parked_0w_kickstand')
    for j in m.actuator_trnid[:,0]:
        name = m.joint(j).name
        if name.startswith(('kickstand','wheel','gripper')): continue
        ET.SubElement(root.find('equality'),'joint',joint1=name,solref='.006 1',
                      polycoef=f'{key.qpos[m.jnt_qposadr[j]]} 0 0 0 0')
    p = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    d = mj.MjData(p)
    mj.mj_resetDataKeyframe(p,d,key.id)
    d.eq_active[p.equality('park_latch').id] = 1
    for _ in range(200):
        mj.mj_step(p,d,nstep=5)
        assert not d.warning.number.any() and not d.ctrl.any()
        yield d,None
    support = [p.geom(g).name for c in d.contact for g in c.geom]
    assert any('parking_stand' in s for s in support) and abs(d.qpos[2]-.15)<.005
    return dict(ticks=1000, peak_motor_command=0, stand_contact=True, passive_detents_assumed=True)

def run(m,mode):
    if mode==1:
        return (yield from park(m))
    if mode==4:
        d=mj.MjData(m)
        controller=FoldController(m,d)
        for _ in range(500):
            for _ in range(5): controller.step()
            yield d,None
        height,_,floor,_=envelope(m,d)
        assert height<=340 and abs(height-floor-controller.cad_height)<.1
        return dict(ticks=controller.ticks, height_mm=height, tangent_mm=height-floor)
    env={0:Balance,2:Arm,3:Gaze}[mode](terrain='flat',randomize=False)
    obs,_=env.reset(seed=9,options=dict(speed=0.,expression=0.,disturbance_Nm=0.))
    samples=[]
    for i in range({0:600,2:65,3:160}[mode]):
        if mode==0: action=balance(obs,i)
        elif mode==2: action=lift(env,i)
        else:
            t=i*2*np.pi/125
            env.gaze[:]=[0,.052*np.sin(t),.085*np.cos(t)]
            env.command[21:]=.18+.36*np.sin(3*t)*np.array([1.,-1.])
            action=level(env.observe())
        obs,_,failed,_,info=env.step(action)
        assert not failed and not env.brake,(mode,i,info)
        if mode==3:
            assert all(env.data.eq_active[env.model.equality('ball_head_'+str(j)).id] for j in range(1,7))
            samples.append([*env.head_angles[1:],*env.data.qpos[env.drive.q[21:]]])
        yield env.data, env if mode==2 else None
    result=dict(ticks=env.ticks)
    if mode==0:
        assert abs(env.base[1])<.1
        result.update(pitch_rad=float(env.base[1]))
    if mode==2:
        assert info['pad_contacts']==4 and info['payload_lift_m']>.025 and abs(env.lean)>.04
        result.update(lift_mm=1000*info['payload_lift_m'],counterlean_rad=float(env.lean))
    if mode==3:
        swings=np.ptp(samples,axis=0)
        assert np.all(swings>[.03,.08,.3,.3]),swings
        result.update(rod_constraints=6,pitch_yaw_antenna_span_rad=swings.tolist())
    env.close()
    return result

def overlay(view,arm):
    scene=view.user_scn
    scene.ngeom=0
    if arm is None:return
    for name in ('crossbar','handle_L','handle_R'):
        i=arm.model.geom(name).id
        mj.mjv_initGeom(scene.geoms[scene.ngeom],mj.mjtGeom.mjGEOM_BOX,arm.model.geom_size[i],
                        arm.data.geom_xpos[i],arm.data.geom_xmat[i],np.array([1,.4,.09,1],np.float32))
        scene.ngeom+=1

def main():
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('--headless',action='store_true')
    args.add_argument('--once',action='store_true')
    opts=args.parse_args()
    m=load_model()
    if opts.headless:
        results={}
        for i,label in enumerate(MODES):
            it=run(m,i)
            while True:
                try:d,_=next(it)
                except StopIteration as ex:
                    results[label]=ex.value
                    print(label,ex.value,flush=True)
                    break
                assert np.isfinite(d.qpos).all() and not d.warning.number.any()
        OUT.write_text(json.dumps(dict(modes=results,source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                                      passed=True),indent=2)+'\n')
        return
    import mujoco.viewer as viewer
    requests=[]
    def key(k):
        if 49<=k<=53: requests.append(k-49)
    display=mj.MjData(m)
    with viewer.launch_passive(m,display,key_callback=key,show_left_ui=False,show_right_ui=False) as view:
        view.cam.azimuth=130
        view.cam.elevation=-12
        view.cam.distance=.91
        view.cam.lookat[:]=[0,0,.22]
        mode=0
        while view.is_running():
            requests.clear()
            print(mode+1,MODES[mode],flush=True)
            view.set_texts((None,None,f'ALICE   /   0{mode+1}    {MODES[mode]}', '1 - 5   select mode'))
            start=time.perf_counter()
            last=-1
            for d,arm in run(m,mode):
                if not view.is_running() or requests:break
                if d.time-last<.016:continue
                last=d.time
                with view.lock():
                    display.qpos[:]=d.qpos[:m.nq]
                    display.time=d.time
                    mj.mj_forward(m,display)
                    overlay(view,arm)
                view.sync()
                time.sleep(max(0,start+d.time-time.perf_counter()))
            end=time.perf_counter()+.55
            while view.is_running() and not requests and time.perf_counter()<end:
                view.sync()
                time.sleep(.025)
            if opts.once and mode==4:return
            mode=requests[-1] if requests else (mode+1)%5

if __name__=='__main__':main()
