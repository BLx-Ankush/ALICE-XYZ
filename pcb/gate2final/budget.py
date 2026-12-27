"""Preliminary DC bound on archived boards under the requested 100 ms load."""
from snapshot import *
source=read(B/'pcb/exports/board2_power_upstream.json')['total_ohms']
r=read(B/'pcb/exports/board2_power_copper.json')['ohms']
def screen(duty,joint,pure,external):
    # Optimistic for step response. No transient, no losses in auxiliary converters.
    current=10.74*duty
    for i in range(32):
        bus=10.2-source*(current+.25)-current*(.01317*.56+joint*4)
        current=10.74*duty+(3*6+1.25*5)/bus
    extra=0 if pure else r['input']+r['sw']+r['sense']+r['servo_out']+.00093+.0033+.0015
    return dict(duty=duty,mated_contact_mOhm=joint*1e3,ideal_lossless=pure,trunk_A=current,trunk_V=bus,servo_V=duty*bus-10.74*extra,battery_terminal_V=10.2-.035*(current+.25))
if __name__=='__main__':
    trials=[screen(d,j,ideal,0) for d in [.98,1.] for j in [.0005,.003,.005] for ideal in [True,False]]
    print(*trials[-6:],sep='\n')
    (E/'trunk_feasibility.json').write_text(json.dumps(dict(archived_source_ohms=source,conditions='10.2 V OCV, 10.74 A servo, 3 A micro, 1.25 A logic, 0.25 A pelvis, 280 mm per lead, 4 interfaces. Optimistic ideal auxiliary stages. No BMS trip assumed.',bounds=trials),indent=2))

