"""Checkpoint the full matrix. First certify the adjacency graph, then fill far pairs."""
from audit_gate1_zero_gap_freeze import *
def complete():
    parts=split(load())
    h=sha(FULL)
    g=read(DIR/'graph.json')
    assert h==g['assembly']
    checkpoint=TMP/('pairs_'+h+'.csv')
    with (DIR/'pair_distances.csv').open() as f:rows=list(csv.reader(f))
    done={}
    if '--reuse' in sys.argv:
        from precision_delta import proof
        prior=TMP/'before_service'/FULL.name
        a,b=proof(prior),proof(FULL)
        assert set(a)==set(b)
        same={k for k in a if a[k]==b[k]}
        with (TMP/('pairs_'+sha(prior)+'.csv')).open() as f:
            for x,y,d in csv.reader(f):
                if {x.split('#')[0],y.split('#')[0]}<=same:done[x,y]=float(d)
    if checkpoint.exists():
        with checkpoint.open() as f:
            for row in csv.reader(f):
                if len(row)==3:done[tuple(row[:2])]=float(row[2])
    import random
    todo=[r for r in rows[1:] if not r[3] and tuple(r[:2]) not in done]
    random.Random(631).shuffle(todo)
    start=time.monotonic()
    with checkpoint.open('a',newline='') as f:
        writer=csv.writer(f)
        for i,(a,b,lb,_) in enumerate(todo):
            d=parts[a].distToShape(parts[b])[0]
            if d<.5 or not math.isfinite(d) or d<float(lb)-1e-4:
                # OCCT solid containment can classify a remote point as
                # inside a curved shell. Disjoint certified bounds exclude
                # containment. Recompute on every boundary shell pair.
                raw=d
                d=min(x.distToShape(y)[0] for x in parts[a].Shells for y in parts[b].Shells)
                print('shell fallback',a,b,lb,raw,d,flush=True)
                if d<.5 or not math.isfinite(d) or d<float(lb)-1e-4:raise ValueError((a,b,d,lb))
            done[a,b]=d
            writer.writerow([a,b,d])
            if i%100==0:
                f.flush()
                print(i,len(todo),round(time.monotonic()-start,2),flush=True)
    for r in rows[1:]:
        if not r[3]:r[3]=done[tuple(r[:2])]
    assert h==sha(FULL)
    with (DIR/'pair_distances.csv').open('w',newline='') as f:csv.writer(f).writerows(rows)
    g.update(exact_calls=len(rows)-1,remaining_exact_calls=0,method='Exhaustive pairwise OCCT distToShape, adjacency pre-certified by safe bounding-box rejection.')
    write(DIR/'graph.json',g)
if __name__=='__main__':
    complete()
    ledger()
