"""Gate 2B independent ngspice and Python ODE comparison of the powered rail network.
Run from ALICE root with KICAD_BIN set. Use b2_copper.py once after each PCB revision.
"""
import os,ctypes as ct,json,hashlib,math,sys
from pathlib import Path
import numpy as np
from scipy.integrate import solve_ivp
D=Path(__file__).resolve().parent; ROOT=D.parents[1]; E=D.parent/'exports'
def load(n):return json.loads((E/f'board2_power_{n}.json').read_text())
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
up=load('upstream')
assert up['pcb_sha256']==sha(ROOT/'pcb/pelvis_power_board/alice_pelvis_power.kicad_pcb')
boardfile=ROOT/'pcb/torso_expression_board/alice_torso_manip.kicad_pcb'
if '--estimate' in sys.argv:
    board={'pcb_sha256':None,'ohms':dict(input=.001,sw=.001,sense=.001,servo_out=.008,feed5=.006,feed6=.005,iso=.004,switch5=.002,switch6=.002,logic=.012,mcu=.003,micro=.021)}
    E=ROOT/'.cache/power2'
else:
    board=load('copper')
    assert board['pcb_sha256']==sha(boardfile)
r=board['ohms']
# Each branch has measured-from-layout supply and distribution paths. Return spread
# is included in the upper-body output. Shared negative lead included in R_trunk.
harness=dict(one_way_m=.280,main_m=.240,main_awg=14,main_max_OD_mm=2.4,main_ohm_m=.009,main_ideal_ohm_m=.008286,
    tail_each_m=.020,tail_awg=18,tail_ohm_m=.02095,junction_count=4,junction_ohm=.0002,contact_pairs=4,contact_ohm=.002)
assert abs(harness['main_m']+2*harness['tail_each_m']-harness['one_way_m'])<1e-9
wire=2*harness['main_m']*harness['main_ohm_m']+4*harness['tail_each_m']*harness['tail_ohm_m']+harness['junction_count']*harness['junction_ohm']
baseline=2*harness['one_way_m']*harness['tail_ohm_m']
harness.update(wire_and_splices_ohm=wire,baseline_all_awg18_ohm=baseline)
step=2e-6
dll=Path(os.environ['KICAD_BIN'])/'ngspice.dll'
ng=ct.CDLL(str(dll))
log=[]
@ct.CFUNCTYPE(ct.c_int,ct.c_char_p,ct.c_int,ct.c_void_p)
def msg(s,*_):log.append(s.decode(errors='replace'));return 0
@ct.CFUNCTYPE(ct.c_int,ct.c_int,ct.c_bool,ct.c_bool,ct.c_int,ct.c_void_p)
def end(k,*_):log.append(f'Exit {k}');return 0
class Vector(ct.Structure):
    _fields_=[('name',ct.c_char_p),('type',ct.c_int),('flags',ct.c_short),('real',ct.POINTER(ct.c_double)),('complex',ct.c_void_p),('length',ct.c_int)]
ng.ngGet_Vec_Info.restype=ct.POINTER(Vector)
def command(s):
    if ng.ngSpice_Command(s.encode()):raise RuntimeError(log[-15:])
def vector(n):
    q=ng.ngGet_Vec_Info(n.encode())
    if not q:raise ValueError((n,log[-10:]))
    a=q.contents
    return np.ctypeslib.as_array(a.real,(a.length,)).copy()
ng.ngSpice_Init(msg,None,end,None,None,None,None)
command('set noaskquit')
command('set nomoremode')
def case(name):
    regen=name=='brake_block'
    soft=name=='soft_start'
    brown=name=='brownout'
    measured='terminal' in name
    duty=.98 if '98pct' in name else .99
    start=0 if soft else .002
    edge=.005 if soft else .0001 if regen or brown else .00001
    dur=.002 if soft else .04 if regen else .01 if brown else .1
    a=14.6 if regen else 12.8 if soft or brown else 10.2
    b=15.403 if regen else 7.5 if brown else a
    t=[0,start,start+edge,start+edge+dur,start+2*edge+dur,start+2*edge+dur+.002] if not soft else [0,edge,edge+dur]
    def pulse(v,w):return [v,v,w,w,v,v] if not soft else [v,w,w]
    source=pulse(a,b)
    upper=pulse(0 if soft else .30,.3 if soft or regen or brown else 6.4 if 'derated' in name else 10.)
    en=pulse(0 if soft else 1,1)
    micro=3 if 'micro3' in name else .1
    # Board 1 is assumed to be powered up before Board 2. 0.25 A baseline for Board 1 logic.
    pack=0 if regen else up['total_ohms']-(up['source_ohms']['battery'] if measured else 0)
    if '30mohm' in name:pack+=.030-up['source_ohms']['battery']
    use18='all18' in name
    trunk=(baseline if use18 else wire)+4*(.005 if 'contact5' in name else harness['contact_ohm'])
    inp=dict(t_s=t,source_V=source,servo_A=upper,enable=en,micro_A=micro,logic_A=1.25,ldo_A=.425,source_ohms=pack,trunk_ohms=trunk,
        duty_limit=duty,wire_design='all AWG18' if use18 else 'AWG14 with AWG18 tails',
        location='J4.1' if regen else 'loaded battery terminals' if measured else 'open-circuit battery')
    # name, reference, L, C, ESR, path (FET+DCR+sense+Cu), current damping,
    # duty pole, duty limit, feed path, isolation drop, conversion factor
    channels=[('s',11.6,1.5e-6,.0007,.04/7,.00093+.0033+.0015+r['sw']+r['sense'],.055,12e-6,duty,r['input'],0,1.),
              ('a',.596*10.07,10e-6,.000244,.015,.065+r['switch6'],.32,4e-6,.95,r['feed6'],0,.965),
              ('f',.596*8.39,10e-6,.000344,.010,.065+r['switch5'],.32,4e-6,.95,r['feed5']+r['iso'],.4,.965)]
    return inp,channels
def ng_run(name,i,ch):
    t=i['t_s']
    def pwl(u):return 'PWL('+' '.join(f'{a:.12g} {v:.12g}' for a,v in zip(t,u))+')'
    R=i['source_ohms'];Rh=i['trunk_ohms']
    c=f"""ALICE Board 02 {name} / averaged closed-loop network
.option method=gear maxord=2 reltol=3e-6 abstol=1e-9 vntol=1e-7 itl4=200
Vbat bat 0 {pwl(i['source_V'])}
Vlift lift 0 {pwl(i['servo_A'])}
Venable en 0 {pwl(i['enable'])}
Bsource src 0 V=v(bat)-{R}*.25
Rh src x {Rh+R}
Lt x j 240n
Ct j 0 600u
Ibias j 0 0.025
"""
    for k,ref,L,C,esr,path,damp,tau,limit,feed,drop,eff in ch:
        load={'s':'v(lift)','a':str(i['micro_A'])+'*v(en)','f':str(i['logic_A'])+'*v(en)'}[k]
        bias={'s':0,'a':i['micro_A'],'f':i['logic_A']}[k]
        c+=f"""* Channel {k}
Bvin{k} in{k} 0 V=max(0,v(j)-{drop}-{feed}*v(d{k})*i(L{k})/{eff})
Bcmd{k} cmd{k} 0 V=min({limit},max(0,({ref}*v(en)+1.6*({ref}*v(en)-v(o{k}))-{damp}*i(L{k})+{(path+damp)*bias}*v(en))/max(1,v(in{k}))))
Rctl{k} cmd{k} d{k} 1k
Cctl{k} d{k} 0 {tau*.001}
Bsw{k} pwm{k} 0 V=v(d{k})*v(in{k})
Bdraw{k} j 0 I=v(d{k})*i(L{k})/{eff}
L{k} pwm{k} y{k} {L}
Rcu{k} y{k} o{k} {path}
Resr{k} o{k} c{k} {esr}
Cout{k} c{k} 0 {C}
Bload{k} o{k} 0 I={load}
"""
    c+=f"""Bservo servo 0 V=v(os)-v(lift)*{r['servo_out']}
Bmicro micro 0 V=v(oa)-v(en)*{r['micro']*i['micro_A']}
Blogic logic 0 V=v(of)-v(en)*{r['logic']*i['logic_A']}
Bldo 0 mcu I=max(0,min(1,(min(3.3*v(en),v(logic)-.36)-v(mcu))/.030))
Bmcu mcu 0 I={i['ldo_A']}*min(v(en),max(0,v(mcu)/.4))
Cmcu mcu 0 30u
Rleak mcu 0 100meg
Bmodule module 0 V=v(mcu)-v(en)*{r['mcu']*i['ldo_A']}
.tran {step} {t[-1]} 0 {step}
.end
"""
    file='b2_'+name+'.cir'
    Path(file).write_text(c)
    log.clear();command('source '+file);command('run')
    (E/('board2_power_'+name+'.log')).write_text('\n'.join(log))
    a=np.column_stack([vector(q) for q in ['time','j','servo','micro','logic','module','lt#branch','os','oa','ls#branch','la#branch','lf#branch']])
    command('destroy all')
    assert np.isfinite(a).all() and abs(a[-1,0]-t[-1])<1e-7,log[-10:]
    return a
def independent(i,ch):
    # Adaptive implicit integration on energy states, split at each PWL break.
    R=i['source_ohms'];Rt=R+i['trunk_ohms']
    u=i['micro_A'];w=i['logic_A'];ld=i['ldo_A']
    def equations(y,bat,upper,en,readout=False):
        it,j,mcu=y[:3]
        dy=[(bat-.25*R-j-it*Rt)/240e-9,0,0]
        total=.025
        v=[]
        for z,(_,ref,L,C,esr,path,damp,tau,limit,feed,drop,eff) in enumerate(ch):
            il,cap,duty=y[3+3*z:6+3*z]
            load=(upper,u*en,w*en)[z]
            bias=(0,u*en,w*en)[z]
            out=cap+(il-load)*esr
            target=ref*en
            current=il*duty/eff
            voltage=max(j-drop-current*feed,0.)
            correction=(target-out)*1.6-(il-bias)*damp+path*bias
            command=min(limit,max(0.,(target+correction)/max(voltage,1.)))
            dy.extend(((duty*voltage-il*path-out)/L,(il-load)/C,(command-duty)/tau))
            total+=current
            v.append(out)
        dy[1]=(it-total)/.0006
        logic=v[2]-w*en*r['logic']
        reg=min(3.3*en,logic-.36)
        dy[2]=(min(1.,max(0.,(reg-mcu)/.03))-ld*min(en,max(0.,mcu/.4))-mcu/1.e8)/30.e-6
        if readout:return j,v[0]-upper*r['servo_out'],v[1]-u*en*r['micro'],logic,mcu-ld*en*r['mcu'],it,v[0],v[1],y[3],y[6],y[9]
        return dy
    points=np.column_stack([i[k] for k in ('t_s','source_V','servo_A','enable')])
    a,b,s,e=points[0]
    y=[0,b,3.3*e,s,min(11.6,b*.98)*e,min(.98,11.6/b)*e,u*e,6*e,6/b*e,w*e,5*e,5/b*e]
    initial=solve_ivp(lambda t,y:equations(y,b,s,e),(0,.004),y,method='Radau',rtol=3e-7,atol=2e-9)
    assert initial.success
    y=initial.y[:,-1]
    records=[]
    for a,b in zip(points,points[1:]):
        t0,t1=a[0],b[0];slopes=(b[1:]-a[1:])/(t1-t0)
        def inputs(t):return a[1:]+slopes*(t-t0)
        sol=solve_ivp(lambda t,y:equations(y,*inputs(t)),(t0,t1),y,method='Radau',rtol=1e-7,atol=1e-9,max_step=.0003,dense_output=True)
        assert sol.success
        y=sol.y[:,-1]
        times=np.unique(np.r_[sol.t,np.linspace(t0,t1,round((t1-t0)/step)+1)])
        records.extend([t,*equations(x,*inputs(t),True)] for t,x in zip(times,sol.sol(times).T))
    return np.asarray(records)
cols='time_s input_V servo_V micro_V logic_V mcu_V trunk_A servo_local_V micro_local_V servo_L_A micro_L_A logic_L_A'.split()
def stats(y):
    d={}
    for j,k in enumerate(cols[1:],1):
        label,unit=k.rsplit('_',1)
        for tag,f in [('min',np.min),('peak',np.max)]:d[label+'_'+tag+'_'+unit]=float(f(y[:,j]))
    return d
def valid(x):
    return max(x['servo_local_peak_V'],x['servo_peak_V'])<=12.4 and max(x['micro_peak_V'],x['micro_local_peak_V'])<=6.3 and x['servo_min_V']>=9 and x['logic_min_V']>=4.75 and x['mcu_min_V']>=3.25
def main():
    os.chdir(E if '--estimate' in sys.argv else D)
    result={}
    for n in ['surge_ocv','brake_block','surge_ocv_98pct','surge_ocv_all18','surge_ocv_all18_98pct','surge_terminal','surge_terminal_98pct','surge_ocv_contact5','surge_ocv_micro3','soft_start','brownout','surge_ocv_30mohm_98pct','derated_ocv_98pct']:
        i,ch=case(n)
        a=ng_run(n,i,ch)
        b=independent(i,ch)
        x,y=stats(a),stats(b)
        delta={k:abs(v-y[k]) for k,v in x.items()}
        dv=max(v for k,v in delta.items() if k.endswith('_V'))
        da=max(v for k,v in delta.items() if k.endswith('_A'))
        cross=dv<.015 and da<.12
        ok=valid(x) and valid(y)
        result[n]=dict(input=i,ngspice=x,python_implicit=y,absolute_deltas=delta,cross_check=cross,meets_limits=ok)
        print(n,'servo %.5f..%.5f micro %.5f logic %.5f MCU %.5f peak A %.4f'%(x['servo_min_V'],x['servo_peak_V'],x['micro_local_peak_V'],x['logic_min_V'],x['mcu_min_V'],x['trunk_peak_A']),ok,cross,'max delta',round(dv,6),round(da,5),flush=True)
        t=np.linspace(0,a[-1,0],round(a[-1,0]/step)+1)
        wave=np.column_stack([t]+[np.interp(t,m[:,0],v) for m in (a,b) for v in m[:,1:].T])
        np.savetxt(E/f'board2_power_{n}.csv',wave,delimiter=',',fmt='%.8g',header='time_s,'+','.join(k+'_'+c for k in ['ng','radau'] for c in cols[1:]),comments='')
    required=['brake_block','surge_ocv','surge_ocv_98pct']
    report=dict(engine='KiCad ngspice.dll and independent scipy Radau integration of coupled differential equations',ngspice_sha256=sha(dll),
        required=required,cases=result,board1_sha256=up['pcb_sha256'],board2_sha256=board['pcb_sha256'],harness=harness,
        modeled_pass=all(result[n]['meets_limits'] and result[n]['cross_check'] for n in required),
        all_crosschecked=all(z['cross_check'] for z in result.values()),physical_measurements=False,
        channels=dict(columns='id reference_V L_H C_F ESR_ohm path_ohm damping_ohm duty_tau_s duty_limit feed_ohm isolation_V conversion_factor'.split(),nominal=case('surge_ocv')[1]),
        hardware_pending=['Frozen J4 uses one supply and one return contact. Nano-Fit 1053131304 rated 8 A per contact. Check pulse ratings, BMS, fusing and temperature.','Load dwell, DC aging, downstream wire drop, inrush and regulator stability require bench measurements.'],
        limitations=['Primary depletion tests use 10.2 V open-circuit source including Rev B pack, leads, protection and routed copper, plus 0.25 A pelvis idle. Terminal sensitivity fixes 10.2 V at battery contacts under load. No leg or wheel surge superimposed.',
        'Proposed 280 mm per conductor. Each uses a 240 mm AWG14 center section at 9 mOhm/m maximum, two 20 mm AWG18 end tails, two 0.2 mOhm transition joints. Four mated pairs assumed at 2 mOhm each. All-AWG18 and 5 mOhm contact sensitivities retained. Verify termination resistance under load, splice envelope, insulation and 2.4 mm outside diameter, pull and flex life. 0.24 uH series inductance. Blocked regen imposes Board 1 peak at J4 for 40 ms. The clamp is not re-solved here.',
        '20 C rasterized DC copper with 20 um barrel plating, point injection, rectangular pad approximation and weighted servo distribution. No measurement of temperature or connector resistance.',
        'Simultaneous 10 A servo load divided 20/20/30/30 percent between arms and Stewart banks. 1.25 A at 5 V includes 0.425 A at 3.3 V for MCU, OLEDs and sensors plus LD19, LEDs and active audio. 0.1 A micro idle, 3 A separate sensitivity.',
        'Averaged, feed-forward compensated converters with assumed dynamics. No switching ripple, semiconductor macromodels, subharmonic checks or cycle-by-cycle limits. 3.3 V LDO current drawn within fixed 5 V budget. Micro and logic voltages include estimated positive feed losses, exclude downstream return spreading. Soft start is a 5 ms command ramp with energized input. Brownout, startup and sensitivity cases are diagnostics, outside the two operating conditions.'],
        references=['https://www.molex.com/en-us/products/part-detail/1053131304','https://www.analog.com/media/en/technical-documentation/data-sheets/3891fa.pdf','https://www.ti.com/lit/ds/symlink/tps54302.pdf'])
    (E/'board2_power_transient_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
if __name__=='__main__':main()

