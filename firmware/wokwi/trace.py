"""Decode Wokwi logic-analyzer edges, including half-duplex servo command traffic."""
from pathlib import Path
import re

def signals(path):
    raw=path.read_text(encoding='ascii',errors='replace')
    match=re.search(r'\$timescale\s*(\d+)\s*(\w+)\s*\$end',raw)
    if not match:
        raise ValueError('Missing VCD timescale')
    scale=int(match[1])*{'ps':1e-6,'ns':1e-3,'us':1.0,'ms':1e3,'s':1e6}[match[2]]
    ids={code:int(label[1:]) for code,label in re.findall(r'\$var\s+\S+\s+1\s+(\S+)\s+([Dd]\d+)\s+\$end',raw)}
    if not ids: raise ValueError('Missing logic analyzer')
    channels={j:[] for j in range(8)}
    t=0
    for rec in raw.splitlines():
        if rec.startswith('#'):
            t=int(rec[1:])*scale
        elif rec[:1] in ['0','1'] and rec[1:] in ids:
            transitions=channels[ids[rec[1:]]]
            bit=int(rec[0])
            if not transitions or bit!=transitions[-1][1]: transitions.append((t,bit))
    return channels

def rise(edges,start=0):
    return next((t for t,b in edges if b and t>start),None)

def decode_uart(edges):
    """1 Mbit/s 8N1 after idle. Ignore malformed starts and framing errors."""
    i=0
    while i<len(edges):
        t,state=edges[i]
        i+=1
        if state or t<10:continue
        # Reject a zero-duration GPIO transition during pin mux initialization.
        # UART 8N1 must still be low at the center of its start bit.
        if i==len(edges) or edges[i][0]<t+.5:continue
        bits=0
        for j in range(9):
            while i<len(edges) and edges[i][0]<t+1.5+j:i+=1
            bits|=edges[i-1][1]<<j
        if bits&256:yield t,bits&255

def packets(edges):
    buf=[]
    for t,x in decode_uart(edges):
        if len(buf)<2 and x!=255:
            buf=[]
            continue
        if not buf:start=t
        buf.append(x)
        if len(buf)==4 and (x<2 or x>176):
            buf=[]
        if len(buf)>=6 and len(buf)==buf[3]+4:
            if sum(buf[2:])%256==255:yield start,buf
            buf=[]

def leds(edges):
    """WS2812, GRB in descending bit order. Ignore reset and partial frames."""
    prev=-1e6
    bits=[]
    for (t,hi),(end,_) in zip(edges,edges[1:]):
        if not hi: continue
        if t-prev>50: bits=[]
        prev=t
        if not .2<=end-t<=1.1:continue
        bits.append(int(end-t>.60))
        if len(bits)==24:
            g,r,b=[sum(bits[j+k]<<(7-k) for k in range(8)) for j in [0,8,16]]
            yield t,(r,g,b)

def analyze(path,role):
    c=signals(path)
    msgs=list(packets(c[5]))
    result={'decoded_valid_commands':len(msgs),'ping_ids':sorted({p[2] for t,p in msgs if p[4]==1})}
    if role=='pelvis':
        for label,channel in [('cliff',0),('pickup',3)]:
            start=rise(c[channel])
            elapsed=[]
            for brake in [1,2]:
                prev=next((b for t,b in reversed(c[brake]) if start and t<start),None)
                edge=rise(c[brake],start) if start and prev==0 else None
                elapsed.append(round(edge-start,3) if edge else None)
            result[label+'_to_brakes_us']=elapsed
        result['kickstand_requested']=any(p[4:7]==[131,42,2] and p[19]==5 and (p[20]+256*p[21])<960 for t,p in msgs if len(p)==23)
        result['torque_disabled']=any(p[2:7]==[254,4,3,40,0] for t,p in msgs)
    else:
        start=rise(c[1])
        result['fold_packets']=sum(1 for t,p in msgs if len(p)==56 and p[4:7]==[131,42,2]
             and t>=5e6 and all(1355<=p[j]+256*p[j+1]<=1363 for j in range(32,49,3))
             and all(p[j]+256*p[j+1]>=2830 for j in [50,53]))
        result['pet_antenna_wiggle']=any(2e6<t<2.3e6 and p[50:52]!=p[53:55] for t,p in msgs if len(p)==56 and p[4:7]==[131,42,2])
        # Directional impulse lags of +3 and +4 samples saturate at +0.12 rad.
        # CAD solve_stewart_ik(heave_z=-4, yaw_deg=degrees(.12)), rounded to STS units.
        target=[1883,1897]*3+[1819,1819]
        outputs=[(t,[p[k]+256*p[k+1] for k in range(32,54,3)])
                 for t,p in msgs if len(p)==56 and p[4:7]==[131,42,2]]
        t_voice=next((t for t,v in outputs if start and t>=start and
                      all(abs(x-y)<=1 for x,y in zip(v,target))),None)
        result['mic_to_positive_yaw_and_perk_packet_us']=round(t_voice-start,3) if t_voice else None
        result['hungry_droop']=any(4e6<t<5e6 and v[6:]==[2615,2615] for t,v in outputs)
        result['hungry_amber']=any(4e6<t<5e6 and rgb==(60,23,0) for t,rgb in leds(c[7]))
        result['speaker_enabled_on_pet']=any(2e6<t<3e6 and bit for t,bit in c[6])
        result['dual_oled_transitions_us']=[round(t,3) for t,b in c[4] if t>0]
        result['dual_oled_happy']=any(2e6<t<3e6 and b==1 for t,b in c[4])
        result['dual_oled_hungry']=any(4e6<t<5e6 and b==0 for t,b in c[4])
    return result

