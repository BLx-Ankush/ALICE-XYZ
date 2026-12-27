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
board=load('copper')
assert board['pcb_sha256']==sha(boardfile)
r=board['ohms']
harness=dict(one_way_m=.280,awg=16,conductor_ohm_per_m=.0145,contact_pairs=4,qualification_ohm_per_joint=.003,nominal_ohm_per_joint=.0005,connector_rating_20C_A=50)
wire=2*harness['one_way_m']*harness['conductor_ohm_per_m']
step=4e-6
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
    regen=name.startswith('brake')
    soft=name=='soft_start'
    brown=name=='brownout'
    measured='terminal' in name
    worst=name.startswith('combined')
    hot='hot' in name
    duty=1.
    start=0 if soft else .002
    edge=.005 if soft else .0001 if regen or brown else .00001
    dur=.002 if soft else .04 if regen else .01 if brown else .1
    a=14.6 if regen else 12.8 if soft or brown or name=='nominal' else 10.8 if name=='pass_through' else 10.2
    b=15.403 if regen else 7.5 if brown else a
    t=[0,start,start+edge,start+edge+dur,start+2*edge+dur,start+2*edge+dur+.002] if not soft else [0,edge,edge+dur]
    def pulse(v,w):return [v,v,w,w,v,v] if not soft else [v,w,w]
    source=pulse(a,b)
    upper=pulse(0 if soft else .30,.3 if soft or regen or brown else 6.4 if 'derated' in name else 10.74 if worst else 10.)
    en=pulse(0 if soft else 1,1)
    micro=3 if 'micro3' in name or worst else .1
    # Board 1 is assumed to be powered up before Board 2. 0.25 A baseline for Board 1 logic.
    pack=0 if regen else up['total_ohms']-(up['source_ohms']['battery'] if measured else 0)
    if '30mohm' in name:pack+=.030-up['source_ohms']['battery']
    contact=.005 if 'contact5' in name else .003 if worst or 'max' in name else .0005
    path_cu=1.216 if hot else 1.
    trunk=(.02095*.56 if 'all18' in name else wire)*path_cu+4*contact
    if hot and not regen:
        pack+=sum(v*.216 for k,v in up['source_ohms'].items() if k not in ['battery','pmos','fuse'])
    tol=1.0145 if 'highref' in name else .9855 if 'lowref' in name else 1.
    inp=dict(t_s=t,source_V=source,servo_A=upper,enable=en,micro_A=micro,micro_steps=pulse(.1,micro) if worst and 'preload' not in name else [micro]*len(t),logic_A=1.25,ldo_A=.425,source_ohms=pack,trunk_ohms=trunk,
        duty_limit=duty,wire_design='AWG18 diagnostic' if 'all18' in name else 'AWG16',joint_ohm=contact,cu_multiplier=path_cu,ref_multiplier=tol,
        location='J4.1' if regen else 'loaded battery terminals' if measured else 'open-circuit battery')
    # name, reference, L, C, ESR, path (FET+DCR+sense+Cu), current damping,
    # duty pole, duty limit, feed path, isolation drop, conversion factor
    series=(.014 if hot else .0108)+.005*path_cu+.0015+.002+path_cu*sum(r[k] for k in ['sw','inductor','boost','sense'])
    channels=[('s',11.4*tol,2.2e-6,.0007,.04/7,series,.085,8e-6,1.65,r['input']*path_cu,0,.975),
              ('a',.596*10.07,10e-6,.000244,.015,.065+r['switch6'],.32,4e-6,.95,r['feed6'],0,.965),
              ('f',.596*8.39,10e-6,.000344,.010,.065+r['switch5'],.32,4e-6,.95,r['feed5']+r['iso'],.4,.965)]
    return inp,channels
def ng_run(name,i,ch):
    t=i['t_s'];t0=i['source_V'][0]
    # Start each loaded trial from an energized input, ramp commands for 4 ms and settle for 3 ms.
    # This avoids ngspice's singular unpowered DC solution. Save the entire preamble separately.
    pre=.007 if i['enable'][0] else 0.
    def pwl(u):
        initial=([0,u[0]] if u is i['enable'] or u is i['servo_A'] else [u[0],u[0]])
        pairs=([(0.,initial[0]),(.004,initial[1])] if pre else [])+[(a+pre,b) for a,b in zip(t,u)]
        return 'PWL('+' '.join(f'{a:.12g} {v:.12g}' for a,v in pairs)+')'
    R=i['source_ohms'];Rh=i['trunk_ohms']
    c=f"""ALICE Board 02 {name} / averaged closed-loop network
.option method=gear maxord=2 reltol=3e-6 abstol=1e-9 vntol=1e-7 itl4=200
Vbat bat 0 {pwl(i['source_V'])}
Vmicroload um 0 {pwl(i['micro_steps'])}
Vlift lift 0 {pwl(i['servo_A'])}
Venable en 0 {pwl(i['enable'])}
Bsource src 0 V=v(bat)-{R}*.25
Rh src x {Rh+R}
Lt x j 240n
Rcin j jc 0.00667
Ct jc 0 600u
Ibias j 0 0.055
"""
    for k,ref,L,C,esr,path,damp,tau,limit,feed,drop,eff in ch:
        load={'s':'v(lift)','a':'v(um)*v(en)','f':str(i['logic_A'])+'*v(en)'}[k]
        bias='v(um)' if k=='a' else str(i['logic_A'])
        if k=='s':
            lower=9.87*i['ref_multiplier']
            c+=f"""* LT8210 window. a = input bridge on fraction, b = output delivery fraction.
Ba a 0 V=min(1,max(0,v(ds)))
Bb b 0 V=1/max(1,v(ds))
Bvins ins 0 V=max(0,v(j)-{feed}*v(a)*i(Ls)/{eff})
Btarget ts 0 V=min({ref}*v(en),max({lower}*v(en),v(ins)-{path}*i(Ls)))
Bcmds cmds 0 V=min({limit},max(0,(v(ts)+1.6*(v(ts)-v(os))+{path}*i(Ls)+{damp}*(v(lift)/v(b)-i(Ls)))/max(1,v(ins))))
Rctls cmds ds 1k
Cctls ds 0 {tau*.001}
Bsw1 pwms 0 V=v(a)*v(ins)
Bdraws j 0 I=v(a)*i(Ls)/{eff}
Ls pwms ys {L}
Rcus ys sw2 {path}
Bsw2 sw2 0 V=v(b)*v(os)
Rleaks os 0 100meg
Bdeliver 0 os I=v(b)*i(Ls)
Resrs os cs {esr}
Couts cs 0 {C}
Bloads os 0 I=v(lift)
"""
            continue
        c+=f"""* Channel {k}
Bvin{k} in{k} 0 V=max(0,v(j)-{drop}-{feed}*v(d{k})*i(L{k})/{eff})
Bcmd{k} cmd{k} 0 V=min({limit},max(0,({ref}*v(en)+1.6*({ref}*v(en)-v(o{k}))-{damp}*i(L{k})+{(path+damp)}*{bias}*v(en))/max(1,v(in{k}))))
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
    c+=f"""Bservo servo 0 V=v(os)-v(lift)*{(r['servo_out']*i['cu_multiplier'])}
Bmicro micro 0 V=v(oa)-v(en)*{r['micro']}*v(um)
Blogic logic 0 V=v(of)-v(en)*{r['logic']*i['logic_A']}
Bldo 0 mcu I=max(0,min(1,(min(3.3*v(en),v(logic)-.36)-v(mcu))/.030))
Bmcu mcu 0 I={i['ldo_A']}*min(v(en),max(0,v(mcu)/.4))
Cmcu mcu 0 30u
Rleak mcu 0 100meg
Bmodule module 0 V=v(mcu)-v(en)*{r['mcu']*i['ldo_A']}
.tran {step} {t[-1]+pre} 0 {step}
.end
"""
    file='b2_'+name+'.cir'
    Path(file).write_text(c)
    log.clear();command('source '+file);command('run')
    (E/('board2_power_'+name+'.log')).write_text('\n'.join(log))
    a=np.column_stack([vector(q) for q in ['time','j','servo','micro','logic','module','lt#branch','os','oa','ls#branch','la#branch','lf#branch']])
    command('destroy all')
    if pre:
        np.savetxt(E/('board2_power_'+name+'_precharge.csv'),a[a[:,0]<pre],delimiter=',',fmt='%.9g',header=','.join(cols),comments='')
        a[:,0]-=pre
        a=a[a[:,0]>=-1e-12]
        assert a[0,0]<step*1.01
    assert not any('singular matrix' in z.lower() or 'transient op started' in z.lower() for z in log), log[:15]
    assert np.isfinite(a).all() and abs(a[-1,0]-t[-1])<1e-7,log[-10:]
    return a
def independent(i,ch):
    # Adaptive implicit integration on energy states, split at each PWL break.
    R=i['source_ohms'];Rt=R+i['trunk_ohms']
    u=i['micro_A'];w=i['logic_A'];ld=i['ldo_A']
    def equations(y,bat,upper,en,u,readout=False):
        it,jc,mcu=y[:3]
        draw=.055+sum(y[3+3*z]*min(1.,y[5+3*z])/ch[z][-1] for z in range(3))
        j=jc+.00667*(it-draw)
        dy=[(bat-.25*R-j-it*Rt)/240e-9,0,0]
        total=.055
        v=[]
        for z,(_,ref,L,C,esr,path,damp,tau,limit,feed,drop,eff) in enumerate(ch):
            il,cap,duty=y[3+3*z:6+3*z]
            load=(upper,u*en,w*en)[z]
            bias=(0,u*en,w*en)[z]
            if z==0:
                a=min(duty,1.)
                b=1/max(duty,1.)
                out=cap+(b*il-load)*esr
                current=a*il/eff
                voltage=max(j-current*feed,0.)
                target=min(ref*en,max(9.87*i['ref_multiplier']*en,voltage-path*il))
                cmd=(target+1.6*(target-out)+path*il+damp*(load/b-il))/max(voltage,1.)
                dy.extend(((a*voltage-il*path-b*out)/L,(b*il-load)/C,(min(limit,max(0,cmd))-duty)/tau))
                total+=current
                v.append(out)
                continue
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
        if readout:return j,v[0]-upper*(r['servo_out']*i['cu_multiplier']),v[1]-u*en*r['micro'],logic,mcu-ld*en*r['mcu'],it,v[0],v[1],y[3],y[6],y[9]
        return dy
    points=np.column_stack([i[k] for k in ('t_s','source_V','servo_A','enable','micro_steps')])
    a,b,s,e,u=points[0]
    y=[0,b,3.3*e,s,min(11.6,b*.98)*e,min(.98,11.6/b)*e,u*e,6*e,6/b*e,w*e,5*e,5/b*e]
    initial=solve_ivp(lambda t,y:equations(y,b,s,e,u),(0,.004),y,method='Radau',rtol=3e-7,atol=2e-9)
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
scenarios='combined_terminal_hot_lowref combined_terminal_hot_preload_lowref combined_terminal_hot_highref combined_terminal_preload combined_terminal_hot_contact5 combined_hot_preload_lowref combined_max combined_hot_lowref brake_block brake_max_highref surge_ocv surge_terminal surge_ocv_contact5 surge_ocv_micro3 surge_ocv_all18 surge_ocv_30mohm derated_ocv pass_through nominal combined_contact5 combined_terminal combined_hot combined_lowref combined_preload soft_start brownout'.split()
def main():
    os.chdir(D)
    result={}
    for n in scenarios:
        i,ch=case(n)
        a=ng_run(n,i,ch)
        b=independent(i,ch)
        x,y=stats(a),stats(b)
        delta={k:abs(v-y[k]) for k,v in x.items()}
        dv=max(v for k,v in delta.items() if k.endswith('_V'))
        da=max(v for k,v in delta.items() if k.endswith('_A'))
        cross=dv<.015 and da<.12
        ok=valid(x) and valid(y)
        def rated(z):
            return max(abs(z['trunk_min_A']),z['trunk_peak_A'])/50<=.72 and (not n.startswith('brake') or z['servo_local_peak_V']<=11.65)
        ok=ok and rated(x) and rated(y)
        if n=='soft_start':
            ok=all(rated(z) and z['servo_local_peak_V']<12.4 for z in [x,y]) and all(m[-1,2]>=9 and m[-1,4]>=4.75 and m[-1,5]>=3.25 for m in [a,b])
        result[n]=dict(input=i,ngspice=x,python_implicit=y,absolute_deltas=delta,cross_check=cross,meets_limits=ok)
        result[n]['ratio']=max(abs(x['trunk_min_A']),x['trunk_peak_A'])/50
        if i['location']=='open-circuit battery':result[n]['pack_terminal_min_V']=float(min(np.interp(a[:,0],i['t_s'],i['source_V'])-(.030 if '30mohm' in n else .035)*(a[:,6]+.25)))
        print(n,'servo %.5f..%.5f micro %.5f logic %.5f MCU %.5f peak A %.4f'%(x['servo_min_V'],x['servo_peak_V'],x['micro_local_peak_V'],x['logic_min_V'],x['mcu_min_V'],x['trunk_peak_A']),ok,cross,'max delta',round(dv,6),round(da,5),flush=True)
        t=np.linspace(0,a[-1,0],round(a[-1,0]/step)+1)
        wave=np.column_stack([t]+[np.interp(t,m[:,0],v) for m in (a,b) for v in m[:,1:].T])
        np.savetxt(E/f'board2_power_{n}.csv',wave,delimiter=',',fmt='%.8g',header='time_s,'+','.join(k+'_'+c for k in ['ng','radau'] for c in cols[1:]),comments='')
    required=list(scenarios)
    report=dict(engine='KiCad ngspice.dll and independent scipy Radau integration of coupled differential equations',ngspice_sha256=sha(dll),
        certification_input='10.2 V at the loaded pack terminals. OCV cases hold the BMS closed for sensitivity only. Gate 3 inhibits heavy lift below 12% SoC and initiates zero-watt park at 5%.',required=required,cases=result,board1_sha256=up['pcb_sha256'],board2_sha256=board['pcb_sha256'],harness=harness,
        modeled_pass=all(result[n]['meets_limits'] and result[n]['cross_check'] for n in required),
        all_crosschecked=all(z['cross_check'] for z in result.values()),physical_measurements=False,
        channels=dict(columns='id reference_V L_H C_F ESR_ohm path_ohm damping_ohm duty_tau_s duty_limit feed_ohm isolation_V conversion_factor'.split(),nominal=case('surge_ocv')[1]),
        hardware_pending=['Validate the complete crimp, tab, screw and copper interface by four-wire resistance and temperature rise measurement. 50 A is the terminal catalog rating at 20 C.','Confirm the actual pack cutoff, BMS debounce, SOA, compensation, reverse current, ripple, heat, inrush and branch protection.'],
        limitations=['10.2 V open circuit, 35 mOhm cell stack, BMS held closed. Report the loaded terminal voltage separately against the 10 V cutoff. 0.25 A pelvis idle, no simultaneous mobility pulse. Terminal cases hold 10.2 V under load.',
        '280 mm one way, 16 AWG, 14.5 mOhm/m, four mated joints. Nominal 0.5 mOhm is a design assumption. Worst accepted 3 mOhm each. Also stress at 5 mOhm. Hot sensitivity multiplies conductor resistance by 1.216 and increases FET loss. No thermal solve.',
        'Two solvers share averaged bridge assumptions with boost energy balance, approximated duty response and 6.67 mOhm input bank ESR. This is not a switching or vendor model. 300 kHz design, 2.2 uH, 700 uF output, 1.5 + 2 mOhm shunts. Only reference high/low sensitivities include assumed tolerance.',
        '3 A micro surge shares 10 us edges with lift. Also run preloaded. 1.25 A logic includes 425 mA MCU. Upper surge split 20/20/30/30. Voltages at PCB distribution exclude servo leads. Startup minima include intentional off interval and settled rails are checked separately. Brownout is the original 7.5 V recovery stress.'],
        references=['https://www.we-online.com/components/products/datasheet/7466303.pdf','https://www.analog.com/media/en/technical-documentation/data-sheets/lt8210.pdf','https://www.coilcraft.com/en-us/products/power/high-voltage-inductors/xal/xal1060/xal1060-222/'])
    (E/'board2_power_transient_report.json').write_text(json.dumps(report,indent=2,allow_nan=False))
if __name__=='__main__':main()

