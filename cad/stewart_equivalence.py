"""Exercise the exported solver with motor torques only. No head resets or fixture forces."""
from pathlib import Path
import hashlib, json, math, sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
import stewart_ik as ik
ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'cad/exports/gate1_final/precision_audit'
xml=ROOT/'rl_training/alice_23dof.xml'
urdf=ROOT/'simulation/alice_23dof.urdf'
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def axisrot(a,t):
    x,y,z=a
    k=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+np.sin(t)*k+(1-np.cos(t))*k@k
def eq():
    src=OUT/('sweep.json' if 'fresh' in sys.argv else 'verified_motion.json')
    poses=json.loads(src.read_text())
    model=mj.MjModel.from_xml_path(str(xml))
    # Kinematic bench. Remove load sag and contacts. Keep actual inertias,
    # free base, torque limits, timesteps and all six closure constraints.
    model.opt.gravity[:]=0
    model.opt.disableflags |= mj.mjtDisableBit.mjDSBL_CONTACT
    robot=ET.parse(urdf)
    motors=['stewart_'+str(i+1) for i in range(6)]
    Q=np.array([model.joint(n).qposadr[0] for n in motors])
    V=np.array([model.joint(n).dofadr[0] for n in motors])
    U=np.array([model.actuator('drive_'+n).id for n in motors])
    neutral=ik.solve_stewart_ik()
    reference=mj.MjData(model)
    mj.mj_forward(model,reference)
    shell=reference.geom('head')
    assert model.geom('head').bodyid[0]==model.body('head_plate').id
    assert robot.find("./link[@name='head_plate']/visual[@name='head']") is not None
    shell_offset=shell.xpos-reference.body('head_plate').xpos
    shell_basis=shell.xmat.reshape(3,3).copy()
    def angles(sol):
        return np.arctan2((sol['B']-ik.HORN_ORIGINS)[:,2],np.sum((sol['B']-ik.HORN_ORIGINS)*ik.W_ZERO,axis=1))
    results=[]
    for p in poses['poses']:
        h=p['head_mm_deg']
        sol=ik.solve_stewart_ik(*h)
        q=angles(sol)-angles(neutral)
        assert np.max(abs(q-np.array([p['command'][n] for n in motors])))<1.e-8
        pos=np.zeros(3)
        R=np.eye(3)
        for k,t in zip(['surge','sway','heave','yaw','pitch','roll'],[*np.array(h[:3])*.001,*np.deg2rad(h[:2:-1])]):
            j=robot.find("./joint[@name='head_"+k+"']")
            pos+=R@np.fromstring(j.find('origin').get('xyz'),sep=' ')
            axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
            if j.get('type')=='prismatic':pos+=R@axis*t
            else:R=R@axisrot(axis,t)
        assert np.linalg.norm(pos*1000-sol['t'])<1e-7 and np.linalg.norm(R-sol['R'])<1e-7
        d=mj.MjData(model)
        assert all(d.eq_active[model.equality('ball_head_'+str(i+1)).id] for i in range(6))
        peak=0
        for i in range(900):
            fraction=min(1,i/400)
            target=q*(fraction*fraction*(3-2*fraction))
            d.ctrl[U]=np.clip(14*(target-d.qpos[Q])-.105*d.qvel[V],*model.actuator_ctrlrange[U].T)
            peak=max(peak,float(np.max(abs(d.ctrl))))
            mj.mj_step(model,d)
        mj.mj_forward(model,d)
        assert not np.any(d.warning.number) and np.isfinite(d.qpos).all()
        tor=d.body('torso')
        plate=d.body('head_plate')
        A=tor.xmat.reshape(3,3).T
        measured=A@(plate.xpos-tor.xpos)
        measured_R=A@plate.xmat.reshape(3,3)
        err=float(np.linalg.norm(measured-pos)*1000)
        deg=math.degrees(math.acos(np.clip((np.trace(R.T@measured_R)-1)/2,-1,1)))
        # Mesh compilation recentres and reorients the local visual. Measure
        # it explicitly as well as the platform reference, with this fixed offset.
        shell_measured=A@(d.geom('head').xpos-tor.xpos)
        shell_R=A@d.geom('head').xmat.reshape(3,3)@shell_basis.T
        shell_mm=float(np.linalg.norm(shell_measured-pos-R@shell_offset)*1000)
        shell_deg=math.degrees(math.acos(np.clip((np.trace(R.T@shell_R)-1)/2,-1,1)))
        closure=[]
        for a,n in enumerate(motors):
            rod=d.body(n+'_rod')
            local=(neutral['P'][a]-neutral['B'][a])*.001
            actual=A@(rod.xpos+rod.xmat.reshape(3,3)@local-tor.xpos)
            closure.append(float(np.linalg.norm(actual-measured-measured_R@ik.P_LOCAL[a]*.001)*1000))
        results.append(dict(index=p['index'],head_mm_deg=h,crank_rad=q.tolist(),measured_crank_rad=d.qpos[Q].tolist(),
            peak_torque_Nm=peak,desired_mm=(pos*1000).tolist(),measured_mm=(measured*1000).tolist(),rotation=measured_R.tolist(),
            position_error_mm=err,orientation_error_deg=deg,rod_error_mm=closure,rank=int(sol['jacobian_rank']),
            shell_position_error_mm=shell_mm,shell_orientation_error_deg=shell_deg,
            passed=bool(max(err,shell_mm)<=.15 and max(deg,shell_deg)<=.15 and max(closure)<.15 and sol['jacobian_rank']==6)))
        print(p['index'],err,deg,max(closure),flush=True)
    data=dict(assembly=poses['assembly'],mjcf=sha(xml),urdf=sha(urdf),solver=mj.__version__,steps_per_sample=900,
        protocol='Independent free-base zero-gravity unloaded bench, contacts off. Six torque-limited crank PD drives ramp from neutral. No assignment to qpos or head. Measure rigid head shell frame on head_plate relative to torso.',
        poses=results,max_mm=max(max(r['position_error_mm'],r['shell_position_error_mm']) for r in results),
        max_deg=max(max(r['orientation_error_deg'],r['shell_orientation_error_deg']) for r in results),
        passed=len(results)==25 and all(r['passed'] for r in results))
    (OUT/'stewart_equivalence.json').write_text(json.dumps(data,indent=2,allow_nan=False))
    if not data['passed']:raise ValueError('closure bench failed')
if __name__=='__main__':eq()
