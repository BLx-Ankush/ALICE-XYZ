"""Locked signal map and connection order. Position in mm from the aft right post."""
import copy, design as rev
G='GND'
S='+11V6_SERVO_UPPER'
A='+3V3_TORSO'
V='+5V_TORSO'
M='+12V_TRUNK'
H='+6V0_MICRO_SERVO'
parts={}
def add(r,v,lid,fp,pos,n,g,back=False):
    assert r not in parts,r
    parts[r]=dict(value=v,lid=lid,fp=fp,at=pos,nets={str(i+1):a for i,a in enumerate(n)},group=g,back=back)
def cap(i,v,pos,n,g,neg=G,back=False,fp='C_0603_1608Metric'):
    add('C'+str(i),v,'Device:C','Capacitor_SMD:'+fp,pos,[n,neg],g,back)
def res(i,v,pos,n,g,back=False):
    add('R'+str(i),v,'Device:R','Resistor_SMD:R_0603_1608Metric',pos,n,g,back)
def j(i,v,pos,n,g,f='SH',orient='Vertical'):
    m=len(n)
    if f=='Nano':fp=f'Connector_Molex:Molex_Nano-Fit_105309-xx0{m}_1x0{m}_P2.50mm_Vertical'
    else:
        style='BM' if orient=='Vertical' else 'SM'
        code=('GHS-TBT' if style=='BM' else 'GHS-TB') if f=='GH' else 'SRSS-TB'
        pitch='1.25' if f=='GH' else '1.00'
        fp=f'Connector_JST:JST_{f}_{style}0{m}B-{code}_1x0{m}-1MP_P{pitch}mm_{orient}'
    add('J'+str(i),v,'Connector_Generic:Conn_01x%02d'%m,fp,pos,n,g)
def take(ref,g=None,pos=None,nets=None):
    d=copy.deepcopy(rev.parts[ref]);assert ref not in parts,ref
    if g:d['group']=g
    if pos:d['at']=pos
    trans={rev.V:V,rev.A:A,rev.S:S,rev.M:M}
    if nets:d['nets']={str(i+1):a for i,a in enumerate(nets)}
    else:d['nets']={k:trans.get(v,v) for k,v in d['nets'].items()}
    parts[ref]=d
def flags(rails):
    for i,n in enumerate(rails): add('#FLG%03d'%i,'PWR_FLAG','power:PWR_FLAG','',(0,0,0),[n],'FLAGS')
def hole(i,x,y,small=False):
    sz='2.2mm_M2' if small else '3.2mm_M3'
    add('H'+str(i),'M2' if small else 'M3','Mechanical:MountingHole','MountingHole:MountingHole_'+sz,(x,y,0),[],'MOUNT')
def signals():
    # WROOM-1 N8, UART0 service pins, native USB and two independent audio RX nets.
    take('U8','SPINE',(13.05,30,90),[G,A,'EN','CAN_TX','CAN_RX',None,'LIDAR_PWM','LIDAR_RX','STS_TXEN','STS_TX','STS_RX','SDA','USB_DM_SOC','USB_DP_SOC',None,'IBAT_ALERT_N','SCL',None,'MIC_WS','MIC_SCK','MIC_SD_FR','MIC_SD_LR',None,None,None,None,'BOOT0','SPI_MOSI','SPI_SCK',None,None,None,'SPK_BCLK','SPK_LRCK','SPK_DIN','U0RXD','U0TXD','SPK_SD_EN','LED_IN',G,G])
    for r,pos in dict(SW1=(23,42.5,0),SW2=(29,42.5,0),R19=(23,46.2,0),R20=(29,46.2,0),C32=(30,39,0),C27=(8.2,18,90),C35=(10,41,0)).items():take(r,'SPINE',pos)
    # Top entry, slide aft above the lower bulkhead sill once unplugged.
    j(15,'J_SERVICE',(16,6,0),[None,'USB_DM','USB_DP',G,'U0TXD','U0RXD'],'SERVICE','GH')
    for r,pos in dict(R21=(25.9,35.9,90),R22=(28,35.9,90),D5=(14.5,11.5,90),D6=(17,11.5,90)).items():take(r,'SERVICE',pos)
    for r,pos in dict(U4=(33,6.2,180),R14=(37,11,0),C8=(29,11,0)).items():
        take(r,'CAN',pos);parts[r]['back']=False
    for r,pos in dict(U5=(37.5,36,0),U6=(37.5,42,0),C15=(42,36,90),C16=(42,42,90),R15=(34,39,90),R16=(34,35,90),D3=(41,46,0)).items():take(r,'SERVO',pos)
    for i,(tag,bus,x,y,ang) in enumerate([('F','FR',42,61,0),('B','FR',24.8,5.5,180),('L','LR',79,32,90),('R','LR',10.8,48,-90)]):
        j(8+i,'J_MIC_'+tag,(x,y,ang),[A,G,'MIC_SCK','MIC_WS','MIC_SD_'+bus],'MIC')
    for i,(x,y) in enumerate([(42,57),(24,10),(73.7,32),(16,43)]):cap(73+i,'100n',(x,y,0),A,'MIC')
    for i,n in enumerate(['FR','LR']):res(33+i,'100k',(26.8+2.1*i,31.5,90),['MIC_SD_'+n,G],'MIC')
    for i,n in enumerate(['SCK','WS']):res(35+i,'0R sync',(26.8+2.1*i,26,90),['MIC_'+n,['SPK_BCLK','SPK_LRCK'][i]],'MIC')
    add('U12','MAX98357A','Audio:MAX98357A','Package_DFN_QFN:TQFN-16-1EP_3x3mm_P0.5mm_EP1.23x1.23mm',(51,53,0),['SPK_DIN',None,G,'SPK_SD_EN',None,None,V,V,'SPK_P','SPK_N',G,None,None,'SPK_LRCK',G,'SPK_BCLK',G],'AUDIO')
    cap(77,'100n',(47.3,54,90),V,'AUDIO')
    cap(78,'10u 10V',(47.3,50.4,0),V,'AUDIO',fp='C_0805_2012Metric')
    res(37,'100k',(51.1,49,0),['SPK_SD_EN',G],'AUDIO')
    j(12,'J_SPEAKER',(51.5,61,0),['SPK_P','SPK_N'],'AUDIO','GH')
    add('U13','74AHCT1G125','74xGxx:74AHCT1G125','Package_TO_SOT_SMD:SOT-23-5',(33,52,0),[G,'LED_IN',G,'LED_DRIVE',V],'LIGHT')
    cap(79,'100n',(37,51,90),V,'LIGHT')
    res(38,'100R',(33,56,0),['LED_DRIVE','LED_DATA'],'LIGHT')
    j(13,'J_TUMMY_LED',(33,61,0),[V,'LED_DATA',G],'LIGHT','GH')
    j(7,'J_LIDAR',(23.5,61,0),[V,'LIDAR_RX','LIDAR_PWM',G],'LIGHT')
    cap(80,'10u 10V',(24,56.6,0),V,'LIGHT',fp='C_0805_2012Metric')
    for i,(x,y) in enumerate([(0,0),(85,0),(85,65),(0,65)]):hole(i+1,x,y)
