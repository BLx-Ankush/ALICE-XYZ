"""Build an offline, deterministic inspection page. Run from the ALICE checkout."""
import csv,json
from pathlib import Path
from verify_gate3 import E,R,integrity,read,sha

HTML=E/'Gate3_Interactive_Harness_Dashboard.html'
def curves():
    folder=R/'pcb/exports'
    report=read(folder/'board2_power_transient_report.json')
    assert report['modeled_pass'] and report['all_crosschecked']
    out={}
    for label,key in [('Loaded pack','combined_terminal'),('Hot / low reference','combined_terminal_hot_lowref'),
                      ('Braking','brake_max_highref')]:
        start=report['cases'][key]['input']['t_s'][1]
        with (folder/f'board2_power_{key}.csv').open(encoding='utf-8-sig') as f:
            rows=[r for r in csv.DictReader(f) if -.2<=1000*(float(r['time_s'])-start)<=1.]
        out[label]={}
        for name,k in [('Servo · V','servo_V'),('Trunk · A','trunk_A'),('Logic · V','logic_V'),('MCU · V','mcu_V')]:
            data=[[round(float(r[x]),7) for x in ['time_s','ng_'+k,'radau_'+k]] for r in rows]
            for row in data:row[0]=round(1000*row[0],4)
            out[label][name]=data
    return out

def generate(report,state):
    assert state['report_sha256']==sha(E/'gate3_verification_report.json')
    assert report['integrity']==integrity()
    sim=report['sim']
    p,t=[report['wokwi'][n]['logic_analyzer'] for n in ('pelvis','torso')]
    stop=p['cliff_stop']
    fold=report['fold']
    metrics=[('Carry height',f"{fold['wheel_tangent_height_mm']:.2f} mm",'Wheel tangent · 340 mm limit'),
             ('Cliff clearance',f"{stop['wheel_margin_mm']:.2f} mm",'Wokwi · dual brake pins'),
             ('Restricted view',f"{min(x['axle_margin_mm'] for x in sim['pit'].values()):.2f} mm",'MuJoCo · least axle clearance'),
             ('Regression',f"{report['spec_tests_passed']} / 18",f"{len(sim['sb3'])} SB3 environments · {sim['tests']} tests")]
    lines={'Cliff':[('Full frame',p['optics']['full_drop_frame_us']),('Left brake',p['cliff_to_brakes_us'][0]),
        ('Right brake',p['cliff_to_brakes_us'][1]),('Deceleration',stop['pipeline_us']),('Model at rest',stop['stop_us'])],
        'Park':[('Deploy to torque off',p['park_to_torque_off_us'])],
        'Pickup':list(zip(['Left brake','Right brake'],p['pickup_to_brakes_us'])),
        'Voice':[('Yaw + perk packet',t['mic_to_positive_yaw_and_perk_packet_us'])]}
    cards=''.join(f'<article>{k}<strong>{v}</strong><small>{s}</small></article>' for k,v,s in metrics)
    locks=''.join(f'<details><summary>Gate {k[-1]} · {v["verified"]} files verified</summary><code>{v["manifest_sha256"]}</code></details>' for k,v in report['integrity'].items())
    page=TEMPLATE.replace('@cards',cards).replace('@locks',locks).replace('@state',state['status']).replace('@rows',
        ''.join(f'<div>{k.replace("_80mm"," · 80 mm").title()}<b>{v["axle_margin_mm"]:.2f} mm</b></div>' for k,v in sim['pit'].items()))
    return page.replace('@data',json.dumps([curves(),lines],separators=(',',':')))

TEMPLATE="""<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content="width=device-width, initial-scale=1">
<title>ALICE / Gate 3 lab</title><style>
*{box-sizing:border-box}body{font:15px system-ui;color:#dce9ee;background:#0b141b;margin:4vh auto;width:min(1160px,94%)}header,section,nav,div{display:flex;align-items:center;justify-content:space-between;gap:12px}section{align-items:stretch;margin:14px 0;flex-wrap:wrap}article{background:#12212b;border:1px solid #2a404d;padding:20px;border-radius:12px;flex:1 1 200px}section.wide article:first-child{flex:1.7 1 460px}section.wide article+article{flex:1 1 310px}h1,strong{font-size:clamp(23px,2.2vw,33px);margin:5px 0;display:block;letter-spacing:-.6px}small,footer,code,svg{color:#9cb3c2;font-size:13px}summary,select{cursor:pointer}select{font:inherit;font-size:13px;background:#0b171f;color:inherit;padding:6px;border:1px solid #3d5461;border-radius:6px}b,a,summary,header small{color:#62e0bf}code{overflow-wrap:anywhere}nav,header{flex-wrap:wrap}svg{width:100%;display:block;touch-action:pan-y}nav,details,div{margin:7px 0}details{padding:7px 0}span{color:#ffbf78}footer{line-height:1.8}#timing div{position:relative;padding:10px 0;border-bottom:2px solid #304450}i{position:absolute;left:0;bottom:-2px;height:2px;background:#62e0bf}#status{font:12px monospace;overflow-wrap:anywhere}output{font:13px monospace}h2{font-size:16px;margin:0 0 12px}a{text-decoration:none}
</style><header><div><b>ALICE</b><h1>Gate 3 lab</h1></div><small id=status>@state</small></header>
<section>@cards</section><section class=wide><article><nav><h2>Board 2 · transient</h2><select id=load aria-label=Case></select><select id=rail aria-label=Rail></select></nav>
<svg id=chart viewBox="0 0 600 224" aria-label="Transient time in milliseconds"></svg>
<output id=point></output></article><article><nav><h2>Wokwi · elapsed µs</h2><select id=eventName aria-label=Event></select></nav>
<aside id=timing></aside><small>From stimulus onset. Deceleration and rest use a constant-friction model.</small></article></section>
<section class=wide><article><h2>MuJoCo · wheel margin</h2>@rows<small>Full view at 0.35 m/s command · restricted 80 mm at 0.15 m/s</small></article>
<article><h2>Frozen inputs · SHA-256</h2>@locks<a href="gate3_verification_report.json">Inspect evidence ↗</a></article></section>
<footer>Simulation only. Carry assumes a stabilizing grip. Park assumes passive detents. Flexible looms are rigid visuals in MuJoCo. Hardware qualification remains open.</footer>
<script>
const [power,events]=@data, el=id=>document.getElementById(id),graph=el('chart');
function select(id,data,fn){let s=el(id);for(let k in data)s.add(new Option(k,k));s.onchange=fn}
function trace(){let a=events[el('eventName').value];el('timing').innerHTML=a.map(([k,t])=>`<div>${k}<b>${t.toFixed(3)}</b><i style="width:${100*t/a.at(-1)[1]}%"></i></div>`).join('')}
function plot(){
 let a=power[el('load').value][el('rail').value],v=a.flatMap(r=>r.slice(1)),lo=Math.min(...v),hi=Math.max(...v),t=a[0][0],dt=a.at(-1)[0]-t,
 X=x=>60+500*(x-t)/dt,Y=y=>187-165*(y-lo)/(hi-lo||1),s='';
 for(let j=0;j<5;j++){let y=lo+j*(hi-lo)/4,x=t+j*dt/4;
 s+=`<path d="M60 ${Y(y)}h500" stroke="#304450"/><text fill="currentColor" x="1" y="${Y(y)+4}">${y.toFixed(4)}</text><text fill="currentColor" x="${X(x)-19}" y="213">${x.toFixed(2)} ms</text>`}
 for(let j of [1,2])s+=`<polyline fill="none" stroke="${j==1?'#62e0bf':'#ffbf78'}" stroke-width="${j==1?3:1.5}" stroke-dasharray="${j==1?'none':'4 5'}" points="${a.map(r=>X(r[0])+','+Y(r[j])).join(' ')}"/>`;
 graph.innerHTML=s+'<path id="cursor" stroke="#fff"/>';
 function show(r){el('cursor').setAttribute('d','M'+X(r[0])+' 12v180');el('point').innerHTML=r[0].toFixed(4)+' ms · <b>ngspice '+r[1].toFixed(5)+'</b> · <span>Radau '+r[2].toFixed(5)+'</span>'}
 graph.onpointermove=e=>{let x=new DOMPoint(e.clientX,e.clientY).matrixTransform(graph.getScreenCTM().inverse()).x;show(a.reduce((p,r)=>Math.abs(X(r[0])-x)<Math.abs(X(p[0])-x)?r:p))};show(a[Math.floor(a.length/2)])
}
select('eventName',events,trace);select('load',power,plot);select('rail',Object.values(power)[0],plot);plot();trace()
</script></html>"""

if __name__=='__main__':
    from verify_gate3 import check
    path=E/'gate3_sha256.json'
    locked=read(path)
    rel=HTML.relative_to(R).as_posix()
    check({k:v for k,v in locked.items() if k!=rel})
    page=generate(read(E/'gate3_verification_report.json'),read(E/'gate3_status.json'))
    import hashlib
    if hashlib.sha256(page.encode()).hexdigest()!=locked[rel]:raise ValueError('Dashboard no longer matches the freeze')
    if not HTML.exists() or HTML.read_bytes()!=page.encode():HTML.write_bytes(page.encode())
    print(HTML)
