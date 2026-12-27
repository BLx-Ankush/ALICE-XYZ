"""Check the published board net schedules against the firmware interfaces."""
from pathlib import Path
import json,csv,re
R=Path(__file__).resolve().parents[2]
F=R/'firmware'
E=R/'pcb/exports'
def netlist(path):
    with path.open(encoding='utf-8-sig') as fp:
        return {row[0]:row[-1].split(' | ') for row in csv.reader(fp) if row}
def run():
    p,t,h,c=[netlist(E/(name+'.csv')) for name in ['board1_bom_review','board2_bom','board3_bom','board3_crown_bom']]
    meta=json.loads((E/'board2_models.json').read_text())['placement']['U8']['pininfo']
    def pads(board):
        pins={}
        for k,info in meta.items():
            signal=board['U8'][int(k)-1]
            pin=info[0]
            if signal=='NC' or signal=='GND' or signal.startswith('+') or signal=='EN':continue
            key={'USB_D-':'IO19','USB_D+':'IO20','TXD0':'IO43','RXD0':'IO44'}.get(pin,pin)
            assert key.startswith('IO'),(pin,signal)
            pins[signal]=int(key[2:])
        return pins
    b1,b2=pads(p),pads(t)
    def src(name):return re.sub(r'\s+','',(F/name).read_text(encoding='utf-8-sig'))
    proto=src('shared_protocol/protocol.h')
    pelvis=src('pelvis_spine_fw/src/main.cpp')
    torso=src('torso_spine_fw/src/main.cpp')
    audio=src('torso_spine_fw/src/media.h')
    for key,net in dict(TX='CAN_TX',RX='CAN_RX',TXEN='STS_TXEN',SERVO_TX='STS_TX',SERVO_RX='STS_RX',
                         SDA_PIN='SDA',SCL_PIN='SCL',ALERT='IBAT_ALERT_N').items():
        assert b1[net]==b2[net] and re.search(key+'='+str(b1[net])+r'[,;]',proto)
    for board in (p,t):
        assert board['U1'][:5]==['GND','GND','IBAT_ALERT_N','SDA','SCL']
    assert p['J17']==t['J14']==['CAN_H','CAN_L']
    assert 'INA=0x40,PCA=0x70,TOUCH=0x1b' in proto
    def array(name,nets):
        assert name+'[]={'+','.join(str(b1[key]) for key in nets)+'}' in pelvis
    array('shutdownPin',[p['J'+str(i)][-1] for i in range(11,15)])
    for i,name in enumerate(['pwm','dir','brk','encA','encB']):
        array(name,[p['J8'][i],p['J9'][i]])
    assert [b1[k] for k in p['J10'][2:7]]==[12,11,13,10,14] and 'imu.begin(12,13,11,10)' in pelvis
    assert 'CS_IMU=10,IMU_INT1=14,VBAT_ADC=3,USB_PRESENT=35' in pelvis
    assert b1['VBAT_ADC']==3 and b1['USB_PRESENT']==35
    assert t['R35']==['MIC_SCK','SPK_BCLK'] and t['R36']==['MIC_WS','SPK_LRCK']
    for key,signal in [('bck_io_num','MIC_SCK'),('ws_io_num','MIC_WS'),('data_in_num','MIC_SD_FR'),
      ('data_in_num','MIC_SD_LR'),('bck_io_num','SPK_BCLK'),('ws_io_num','SPK_LRCK'),('data_out_num','SPK_DIN')]:
        assert key+'='+str(b2[signal])+';' in audio
    assert b2['SPK_SD_EN']==2 and 'digitalWrite(2,' in audio
    assert b2['LED_IN']==1 and 'neopixelWrite(1,' in torso
    assert b2['LIDAR_RX']==15 and 'Serial2.begin(230400,SERIAL_8N1,15,-1)' in torso
    assert b2['LIDAR_PWM']==7 and 'ledcAttachPin(7,0)' in torso
    assert [b2[k] for k in t['J6'][2:4]]==[36,35] and 'eyes.begin(36,-1,35,-1)' in audio
    assert [dict({'+6V0_MICRO_SERVO':'+6V0_ANT','+3V3_TORSO':'+3V3_HEAD'}).get(n,n) for n in t['J6']]==h['J1']
    assert h['J5']==c['J1'] and h['U1'][3:7]==['CS_L','CS_R','DC','OLED_RST']
    assert 'write8(PCA,1,3)' in audio and 'write8(PCA,3,0x30)' in audio
    assert 'TWAI_TIMING_CONFIG_1MBITS()' in src('shared_protocol/io.h')
    for b in (b1,b2):assert [b[k] for k in ['BOOT0','USB_DM_SOC','USB_DP_SOC','U0TXD','U0RXD']]==[0,19,20,43,44]
    return {'pelvis':b1,'torso':b2,'neck':h['J1'],'crown':c['J1'],'passed':True,
            'scope':'BOM nets, WROOM pad map and source constants. Peripheral functionality requires separate tests.'}
if __name__=='__main__':print(run())
