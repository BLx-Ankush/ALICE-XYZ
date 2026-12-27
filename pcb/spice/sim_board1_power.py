"""Functional nonlinear power model. Run with KICAD_BIN set to the KiCad 10 bin folder."""
import os,ctypes as ct,json,math,hashlib
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
E=D.parent/'exports'
T=D.parents[1]/'.cache/board1'
data=json.loads((E/'board1_copper.json').read_text())
assert data['pcb_sha256']==hashlib.sha256((D.parent/'pelvis_power_board/alice_pelvis_power.kicad_pcb').read_bytes()).hexdigest()
def copper(*names):return .001*sum(data['tracks'][n]['mOhm'] for n in names)
common=dict(battery=.035,harness_16AWG_0p4m_loop=.01317*.4,soldered_termination=.0005,via_arrays=.00065,fuse=.002,pmos=.0041,shunt=.002,copper=copper('PACK','FUSED','SAFE','motor_feed'))
R=sum(common.values())
Rs=.4*copper('servo_far')+.001*max(data['return_mOhm'][n] for n in ['J5.4','J6.2','J7.2'])
Ri=.00093+.0033+.0015+copper('sw','inductor_to_sense')
dmax=.99
Rh=copper('hub_far')+.45*copper('plane_bus')+.001*max(data['return_mOhm'][n] for n in ['J5.2','J6.4'])
Rd=2+.004+copper('dump')+.60*copper('plane_bus')+.015
ng=ct.CDLL(str(Path(os.environ['KICAD_BIN'])/'ngspice.dll'))
log=[]
@ct.CFUNCTYPE(ct.c_int,ct.c_char_p,ct.c_int,ct.c_void_p)
def msg(s,*a):
    log.append(s.decode(errors='replace'));return 0
@ct.CFUNCTYPE(ct.c_int,ct.c_int,ct.c_bool,ct.c_bool,ct.c_int,ct.c_void_p)
def end(k,*a):log.append(f'Exit {k}');return 0
class Vector(ct.Structure):
    _fields_=[('name',ct.c_char_p),('type',ct.c_int),('flags',ct.c_short),('real',ct.POINTER(ct.c_double)),('cplx',ct.c_void_p),('length',ct.c_int)]
ng.ngGet_Vec_Info.restype=ct.POINTER(Vector)
def command(s):
    if ng.ngSpice_Command(s.encode()):raise RuntimeError(log[-12:])
def vector(n):
    q=ng.ngGet_Vec_Info(n.encode())
    if not q:raise RuntimeError(log[-12:])
    a=q.contents
    return np.ctypeslib.as_array(a.real,(a.length,)).copy()
ng.ngSpice_Init(msg,None,end,None,None,None,None)
command('set noaskquit')
command('set nomoremode')
command('set numdgt=12')
command('version')
def spice(name,bat,leg,hub,blocked,dur,dt,active,dmax):
    # LMV331 open collector, 1.5 k pullup into an effective gate capacitance
    t0=.001;t1=t0+dur
    def pwl(value):return f'PWL(0 0 {t0} 0 {t0+1e-5} {value} {t1+1e-5} {value} {t1+2e-5} 0)'
    source=f'max(({bat}-v(m))/{R},0)' if blocked else f'({bat}-v(m))/{R}'
    circuit=f"""ALICE Board1 / {name} / behavioral load line, switched dump
.option method=gear maxord=1 reltol=1e-5 abstol=1e-9 vntol=1e-6 itl4=100
Bpack 0 m I={source}
* Current-mode averaged synchronous converter. 1.5 uH, 1.5 mOhm sense.
Bmod cmd 0 V=max(0,min({dmax},(11.6+1.6*(11.6-v(sc))-.055*i(Lservo))/max(v(m),1)))
Rloop cmd duty 1k
Cloop duty 0 12n
Bhigh pwm 0 V=v(m)*v(duty)
Bdraw m 0 I=v(duty)*i(Lservo)+.020
Lservo pwm lx 1.5u
Rloss lx sc {Ri}
Rleads sc s {Rs}
Rhub m wheel {Rh}
Iwheel wheel 0 {pwl(hub)}
Iservo s 0 {pwl(leg)}
Rbulk m c1 .004
C1 c1 0 1000u
Rleg sc c2 .005714286
C2 c2 0 700u
Btvs m 0 I=max(v(m)-16.7,0)/.125
Bcmp sense 0 V=2.5*(1+tanh((v(m)+.051*v(g)-15.3775)/.012))
Bdriver 0 g I=(v(sense)-v(g))/(100+280*v(sense))
Cg g 0 10n
Bdump m 0 I={int(active)}*v(m)/{Rd}*.5*(1+tanh((v(g)-2.35)/.32))
Bdiode iso 0 V=max(v(m)-.4,0)
Breg 0 logic I=max(0,min(2,(min(5,v(iso)-.65)-v(logic))/.05))
Binput m 0 I=v(logic)*max(0,min(2,(min(5,v(iso)-.65)-v(logic))/.05))/.90/max(1,v(iso))
Rfeedback logic 0 100meg
Ilogic logic 0 DC .1
Bldo logic mcu I=max(0,min(1,(min(3.3,v(logic)-.36)-v(mcu))/.030))
Imcu mcu 0 DC .3
Cmcu mcu 0 20u
Rleak mcu 0 100meg
Rhold logic cap .008
Chold cap 0 500u
Cout logic 0 44u
.nodeset v(m)={bat} v(s)={bat} v(g)=0 v(logic)=4.98 v(mcu)=3.291 v(sc)={min(bat*dmax,11.6)} v(duty)={min(dmax,11.6/bat)}
.tran {dt} {t1+.002} 0 {dt}
.end
"""
    (D/(name+'.cir')).write_text(circuit)
    log.clear()
    command('source '+name+'.cir')
    command('run')
    (E/(name+'_ngspice.log')).write_text('\n'.join(log))
    a=np.stack([vector(v) for v in ['time','m','s','wheel','logic','g','mcu','duty','sc']],axis=1)
    assert a[-1,0]>t1+.00199 and np.isfinite(a).all(),log[-12:]
    command('destroy all')
    return a
# Backward Euler companion models. Eliminate d, gate charge, and servo current
# inside each motor KCL evaluation. Regulated DC logic subnetwork remains in
# steady state for the stated fixed logic load while headroom is available.
def python_BE(bat,leg,hub,blocked,dur,dt,active,dmax):
    duty=dmax
    m=bat
    logic=5-.4*.05
    mcu=3.3-.3*.03
    for j in range(8):m=bat-R*(.020+logic*.4/.90/(m-.4))
    g=iL=0.;duty=min(dmax,11.6/m);c1=m;c2=duty*m
    p=1/(.004+dt/.001);q=.040/7+dt/.0007
    tau=dt/12e-6;Ldt=1.5e-6/dt
    a=np.empty((round((dur+.003)/dt)+1,9))
    for i in range(len(a)):
        t=i*dt
        f=min(1.,max(0.,(t-.001)*1e5),max(0.,(.00102+dur-t)*1e5))
        il=leg*f;iw=hub*f
        lo,hi=5.5,23.
        for j in range(48):
            sense=2.5*(1+math.tanh((m+.051*g-15.3775)/.012))
            driver=dt/(1e-8*(100+280*sense))
            gate=(g+driver*sense)/(1+driver)
            load=(.5+.5*math.tanh((gate-2.35)/.32))/Rd if active else 0.
            base=c2-il*q;H=Ri+q+Ldt
            off=Ldt*iL-base
            cur=(off+(duty*m+tau*(11.6+1.6*(11.6-base)))/(1+tau))/(H+tau*(1.6*q+.055)/(1+tau))
            cmd=max(0.,min(dmax,(11.6+1.6*(11.6-base)-(1.6*q+.055)*cur)/m))
            rho=(duty+tau*cmd)/(1+tau)
            cur=(rho*m+off)/H
            sc=base+cur*q
            dc=logic*.4/.9/(m-.4)
            b=1/R if m<bat or not blocked else 0.
            tv=8. if m>16.7 else 0.
            err=(m-bat)*b+(m-c1)*p+rho*cur+.020+dc+iw+tv*(m-16.7)+load*m
            if abs(err)<1e-8:break
            grad=b+p+rho*rho/H+tv+load-dc/(m-.4)
            if err>0:hi=m
            else:lo=m
            trial=m-err/grad
            m=trial if lo<trial<hi and j<7 else .5*(lo+hi)
        else:raise RuntimeError((t,m,err))
        assert m-.4>5.65 and logic>3.66
        g=gate;iL=cur;duty=rho
        c1+=dt/.001*(m-c1)*p
        c2+=dt/.0007*(cur-il)
        a[i]=(t,m,sc-Rs*il,m-iw*Rh,logic,g,mcu,duty,sc)
    return a
def stats(a,active):
    t,m,s,h,v,g,u,d,o=a.T
    dump=active*m/Rd*(.5+.5*np.tanh((g-2.35)/.32))
    return dict(mcu_min_V=float(u.min()),regulator_peak_V=float(o.max()),duty_max=float(d.max()),bus_peak_V=float(m.max()),wheel_peak_V=float(h.max()),servo_min_V=float(s.min()),servo_peak_V=float(s.max()),logic_min_V=float(v.min()),dump_J=float(np.trapezoid(dump**2*2,t)),dump_peak_W=float((dump**2*2).max()),tvs_J=float(np.trapezoid(np.maximum(m-16.7,0)*8*m,t)))
def main():
    os.chdir(D)
    cases={'stand_split':(10.2,7.,7.,False,.1,2e-6,True),'stand_all_servo':(10.2,14.,0.,False,.1,2e-6,True),'brake_accept':(14.6,0.,-6.5,False,.04,2e-6,True),'brake_block':(14.6,0.,-6.5,True,.04,5e-7,True),'passive_only_diagnostic':(14.6,0.,-6.5,True,.04,2e-6,False)}
    for n in ("stand_split","stand_all_servo"):
        cases[n+"_98pct"]=cases[n]
    result={}
    for n,case in cases.items():
        cap=.98 if n.endswith("_98pct") else dmax
        sp=spice(n,*case,cap)
        py=python_BE(*case,cap)
        x=stats(sp,case[-1]);y=stats(py,case[-1])
        delta={k:abs(x[k]-y[k]) for k in x}
        ok=all(q['bus_peak_V']<=16 and q['wheel_peak_V']<=16 and q['logic_min_V']>=4.75 and q['servo_min_V']>=9 and q['servo_peak_V']<=12.4 and q['regulator_peak_V']<=12.4 and q['mcu_min_V']>=3.25 for q in [x,y])
        cross=max(v for k,v in delta.items() if k.endswith('_V'))<.035 and delta['dump_J']<.1
        result[n]=dict(max_duty=cap,input=dict(zip(['V_oc','leg_A','wheel_A','reverse_blocked','duration_s','step_s','active'],case)),ngspice=x,python_implicit=y,absolute_deltas=delta,meets_limits=ok,cross_check=cross)
        print(n,{k:round(v,5) for k,v in x.items()},ok,cross,flush=True)
        waves=np.column_stack([py[:,0]]+[np.interp(py[:,0],sp[:,0],col) for col in sp[:,1:].T]+list(py[:,1:].T))
        np.savetxt(E/(n+'.csv'),waves,delimiter=',',fmt='%.9g',header='time_s,'+','.join(s+'_'+a+('' if a=='duty_ratio' else '_V') for s in ['ng','BE'] for a in ['motor','servo','wheel','logic','gate','mcu','duty_ratio','converter']),comments='')
    report=dict(engine='KiCad 10 ngspice.dll + independent Python backward Euler',common_ohms=common,servo_path_ohms=Rs,converter_ohms=Ri,wheel_path_ohms=Rh,dump_path_ohms=Rd,copper_source=data['pcb_sha256'],cases=result,modeled_pass=all(c['meets_limits'] and c['cross_check'] for k,c in result.items() if not k.startswith('passive')),limitations=['Geometry-derived copper, no bench measurements. Assumed 0.4 m round-trip AWG16, 20 C, 10 us current edges and 400 mA logic including 300 mA on 3V3. Servo load shared 40/40/20 by the five actuators. Max return resistance used for all current.','Averaged 99% typical and 98% sensitivity duty ceilings, 12 us control pole, 1.5 uH servo stage with 20 mA fixed bias, no device-level controller compensation model. Averaged 90% efficient 2 A limited regulator, 0.4 V isolation drop, effective 10 nF dump gate, 2 ohm external load, piecewise TVS. Steady powered operation, no startup or failed 5 V bias.','Extrema and pulse energy compared independently. Switching phase is solver dependent. No proof of braking latency, component SOA, BMS behavior, harness inductance, thermal margin or servo voltage rating.'])
    (E/'board1_power_transient_report.json').write_text(json.dumps(report,indent=2))
    assert report['modeled_pass']
if __name__=='__main__':main()
