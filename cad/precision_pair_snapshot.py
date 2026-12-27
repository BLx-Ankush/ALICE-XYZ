"""Combine hash-bound checkpoints with the certified threshold matrix."""
from precision_delta import *
import csv
def snapshot():
    g=read(DIR/'graph.json')
    assert g['assembly']==sha(FULL)
    with (DIR/'pair_distances.csv').open() as f:rows=list(csv.reader(f))
    pairs={(a,b):[lb,d] for a,b,lb,d in rows[1:]}
    assert len(pairs)==g['pairs']
    prev=TMP/'before_service'/FULL.name
    a,b=proof(prev),proof(FULL)
    same={k for k in a if a[k]==b[k]}
    for path in (prev,FULL):
        f=TMP/('pairs_'+sha(path)+'.csv')
        if not f.exists():continue
        with f.open() as inp:
            for row in csv.reader(inp):
                if len(row)!=3:continue
                x,y,d=row
                if path==prev and not {x.split('#')[0],y.split('#')[0]}<=same:continue
                lb,old=pairs[x,y]
                assert float(d)>=float(lb)-.0001 and float(d)>.5
                if not old:pairs[x,y][1]=d
    total=sum(1 for lb,d in pairs.values() if d)
    if total<g['pairs']:
        with (TMP/'new_matrix.csv').open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(rows[0])
            for (a,b),(lb,d) in pairs.items():w.writerow([a,b,lb,d])
        g.update(exact_calls=total,remaining_exact_calls=g['pairs']-total,method='Per-solid OCCT distToShape, including completed far pairs. Blank exact fields have a certified bounding-box separation exceeding both nearest distances and 0.50 mm.')
        (TMP/'new_matrix.csv').replace(DIR/'pair_distances.csv')
        write(DIR/'graph.json',g)
    print(total,g['pairs'])
if __name__=='__main__':snapshot()
