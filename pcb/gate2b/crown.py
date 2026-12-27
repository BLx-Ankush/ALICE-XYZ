from io_blocks import *
titletext='HEAD    /    CROWN TOUCH DAUGHTERBOARD'
groups={'TOUCH':'AT42QT1070, I2C mode, KEY0 active','FLAGS':'Incoming power'}
P='+3V3_HEAD'
j(1,'J_TOUCH_CROWN',(5.25,3.1,0),[P,G,'SDA','SCL','TOUCH_N'],'TOUCH')
add('U1','AT42QT1070-M','Sensor_Touch:AT42QT1070-M','Package_DFN_QFN:VQFN-20-1EP_3x3mm_P0.45mm_EP1.55x1.55mm',(7.2,8.6,0),[None,None,None,None,'KEY0',None,None,G,P,None,G,'SDA',P,'TOUCH_N','SCL',None,None,None,None,None,G],'TOUCH')
cap(1,'100n',(10.9,9,90),P,'TOUCH')
res(1,'4k7',(3,8.9,90),['KEY0','ELECTRODE'],'TOUCH')
add('TP1','15mm spring','Connector:TestPoint','TestPoint:TestPoint_Pad_D2.0mm',(12.6,3,0),['ELECTRODE'],'TOUCH')
flags([P,G])
marks=[(10,6,'3C',.85,True)]
def supply(track,via):pass
