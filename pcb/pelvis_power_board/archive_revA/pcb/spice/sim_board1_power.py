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
common=dict(battery=.035,harness_16AWG_0p4m_loop=.01317*.4,pair_contacts=.002,fuse=.002,pmos=.0041,shunt=.002,copper=copper('PACK','FUSED','SAFE','motor_feed'))
R=sum(common.values())
Rs=copper('servo_far')+.001+.001*max(data['return_mOhm'][n] for n in ['J5','J6','J7'])
Rh=copper('hub_far')+.001*max(data['return_mOhm'][n] for n in ['J8','J9'])
Rd=2+.004+copper('dump')+.015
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
def spice(name,bat,leg,hub,blocked,dur,dt,active):
    # LMV331 open collector, 1.5 k pullup into an effective gate capacitance
    t0=.001;t1=t0+dur
    def pwl(value):return f'PWL(0 0 {t0} 0 {t0+1e-5} {value} {t1+1e-5} {value} {t1+2e-5} 0)'
    source=f'max(({bat}-v(m))/{R},0)' if blocked else f'({bat}-v(m))/{R}'
    circuit=f"""ALICE Board1 / {name} / behavioral load line, switched dump
.option method=gear maxord=1 reltol=1e-5 abstol=1e-9 vntol=1e-6 itl4=100
Bpack 0 m I={source}
Rservo m s {Rs}
Rhub m wheel {Rh}
Iwheel wheel 0 {pwl(hub)}
Iservo s 0 {pwl(leg)}
Rbulk m c1 .030
C1 c1 0 1000u
Rleg s c2 .040
C2 c2 0 680u
Btvs m 0 I=max(v(m)-16.7,0)/.125
Bcmp sense 0 V=2.5*(1+tanh((v(m)+.051*v(g)-15.3775)/.012))
Bdriver 0 g I=(v(sense)-v(g))/(100+280*v(sense))
Cg g 0 10n
Bdump m 0 I={int(active)}*v(m)/{Rd}*.5*(1+tanh((v(g)-2.35)/.32))
Bdiode iso 0 V=max(v(m)-.4,0)
Breg 0 logic I=max(0,min(2,(min(5,v(iso)-.65)-v(logic))/.05))
Binput m 0 I=v(logic)*max(0,min(2,(min(5,v(iso)-.65)-v(logic))/.05))/.90/max(1,v(iso))
Rfeedback logic 0 100meg
Ilogic logic 0 DC .4
Rhold logic cap .060
Chold cap 0 470u
Cout logic 0 44u
.nodeset v(m)={bat} v(s)={bat} v(g)=0 v(logic)=4.98
.tran {dt} {t1+.002} 0 {dt}
.end
"""
    (D/(name+'.cir')).write_text(circuit)
    log.clear()
    command('source '+name+'.cir')
    command('run')
    (E/(name+'_ngspice.log')).write_text('\n'.join(log))
    a=np.stack([vector(v) for v in ['time','m','s','wheel','logic','g']],axis=1)
    assert a[-1,0]>t1+.00199 and np.isfinite(a).all(),log[-12:]
    command('destroy all')
    return a
# Scalar Newton solve of the Schur complement of the two rail KCL equations.
# The ESR-capacitor branches are replaced at each step by BE companion sources.
def python_BE(bat,leg,hub,blocked,dur,dt,active):
    c1=c2=m=bat
    for _ in range(6):m=bat-R*1.992/.90/(m-.4)
    c1=c2=m;g=0;v=hold=4.98
    p=1/(.03+dt/.001);q=1/(.04+dt/.00068);u=1/(.06+dt/.00047)
    a=np.empty((round((dur+.003)/dt)+1,6))
    for i in range(len(a)):
        t=i*dt
        f=min(1.,max(0.,(t-.001)*1e5),max(0.,(.00102+dur-t)*1e5))
        il=leg*f;iw=hub*f
        old=m
        lo,hi=6.,23.
        for _ in range(65):
            sense=2.5*(1+math.tanh((m+.051*g-15.3775)/.012))
            driver=dt/(1e-8*(100+280*sense))
            gate=(g+driver*sense)/(1+driver)
            load=(.5+.5*math.tanh((gate-2.35)/.32))/Rd if active else 0.
            reg=min(5.,m-1.05)
            c=44e-6/dt
            vo=(reg/.05+u*hold+c*v-.4)/(20+u+c+1e-8)
            io=max(0.,min(2.,(reg-vo)*20))
            if io in (0.,2.):vo=(io-.4+u*hold+c*v)/(u+c+1e-8)
            dc=vo*io/.9/(m-.4)
            servo=(m+Rs*(q*c2-il))/(1+Rs*q)
            b=1/R if m<bat or not blocked else 0.
            tv=8. if m>16.7 else 0.
            err=(m-bat)*b+(m-c1)*p+(m-servo)/Rs+dc+iw+tv*(m-16.7)+load*m
            grad=b+p+q/(1+Rs*q)+tv+load-dc/(m-.4)
            if abs(err)<1e-8:break
            if err>0:hi=m
            else:lo=m
            trial=m-err/grad
            m=trial if lo<trial<hi and _<6 else .5*(lo+hi)
        else:raise RuntimeError((t,old,m,err))
        g=gate
        c1+=dt/.001*(m-c1)*p
        c2+=dt/.00068*(servo-c2)*q
        v=vo;hold+=dt/.00047*(v-hold)*u
        a[i]=(t,m,servo,m-iw*Rh,vo,g)
    return a
def stats(a,active):
    t,m,s,h,v,g=a.T
    dump=active*m/Rd*(.5+.5*np.tanh((g-2.35)/.32))
    return dict(bus_peak_V=float(m.max()),wheel_peak_V=float(h.max()),servo_min_V=float(s.min()),servo_peak_V=float(s.max()),logic_min_V=float(v.min()),dump_J=float(np.trapezoid(dump**2*2,t)),dump_peak_W=float((dump**2*2).max()),tvs_J=float(np.trapezoid(np.maximum(m-16.7,0)*8*m,t)))
def main():
    os.chdir(D)
    cases={'stand_split':(10.2,7.,7.,False,.1,5e-6,True),'stand_all_servo':(10.2,14.,0.,False,.1,5e-6,True),'brake_accept':(14.6,0.,-6.5,False,.04,2e-6,True),'brake_block':(14.6,0.,-6.5,True,.04,5e-7,True),'passive_only_diagnostic':(14.6,0.,-6.5,True,.04,2e-6,False)}
    result={}
    for n,case in cases.items():
        sp=spice(n,*case)
        py=python_BE(*case)
        x=stats(sp,case[-1]);y=stats(py,case[-1])
        delta={k:abs(x[k]-y[k]) for k in x}
        ok=all(q['bus_peak_V']<=16 and q['wheel_peak_V']<=16 and q['logic_min_V']>=4.75 and q['servo_min_V']>=9 for q in [x,y])
        cross=max(v for k,v in delta.items() if k.endswith('_V'))<.035 and delta['dump_J']<.1
        result[n]=dict(input=dict(zip(['V_oc','leg_A','wheel_A','reverse_blocked','duration_s','step_s','active'],case)),ngspice=x,python_implicit=y,absolute_deltas=delta,meets_limits=ok,cross_check=cross)
        print(n,{k:round(v,5) for k,v in x.items()},ok,cross,flush=True)
        waves=np.column_stack([py[:,0]]+[np.interp(py[:,0],sp[:,0],col) for col in sp[:,1:].T]+list(py[:,1:].T))
        np.savetxt(E/(n+'.csv'),waves,delimiter=',',fmt='%.9g',header='time_s,'+','.join(s+'_'+a+'_V' for s in ['ng','BE'] for a in ['motor','servo','wheel','logic','gate']),comments='')
    report=dict(engine='KiCad 10 ngspice.dll + independent Python backward Euler',common_ohms=common,servo_path_ohms=Rs,wheel_path_ohms=Rh,dump_path_ohms=Rd,copper_source=data['pcb_sha256'],cases=result,modeled_pass=all(c['meets_limits'] and c['cross_check'] for k,c in result.items() if not k.startswith('passive')),limitations=['Geometry-derived copper, no bench measurements. Assumed 0.4 m round-trip AWG16, 20 C, 10 us current edges and 400 mA logic.','Averaged 90% efficient 2 A limited regulator, 0.4 V isolation drop, effective 10 nF dump gate, 2 ohm external load, piecewise TVS. Steady powered operation, no startup or failed 5 V bias.','Extrema and pulse energy compared independently. Switching phase is solver dependent. No proof of braking latency, component SOA, BMS behavior, harness inductance, thermal margin or servo voltage rating.'])
    (E/'board1_power_transient_report.json').write_text(json.dumps(report,indent=2))
    assert report['modeled_pass']
if __name__=='__main__':main()
