from snapshot import *
import csv,sys
sys.path.insert(0,str(D))
from design import parts
with (E/'board1_bom_review.csv').open('w',newline='',encoding='utf-8-sig') as file:
    w=csv.writer(file)
    w.writerow(['Ref','Value','Group','Symbol','Footprint','Layer','Populate','X_mm','Y_mm','deg','Pads 1..N'])
    for r,p in parts.items():
        if p['fp']:w.writerow([r,p['value'],p['group'],p['lid'],p['fp'],'B' if p.get('back') else 'F','DNP' if r=='R5' else 'review',*p['at'],' | '.join(x or 'NC' for x in p['nets'].values())])
