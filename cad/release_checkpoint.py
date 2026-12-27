"""Commit a consistent snapshot for the staged matrix and refresh the ledger."""
from audit_gate1_zero_gap_freeze import *
from precision_delta import proof
B=ROOT/'.cache/release1'
def snapshot():
    src=B/'matrix'
    g=read(src/'graph.json')
    assert sha(FULL)==g['assembly']==sha(B/'stage'/FULL.name)
    raw=list(csv.reader((src/'pair_distances.csv').open()))
    assert len(raw)==g['pairs']+1
    pairs={tuple(r[:2]):r for r in raw[1:]}
    with (TMP/('pairs_'+g['assembly']+'.csv')).open() as f:
        for line in f:
            if not line.endswith('\n'):continue
            a,b,d=line.strip().split(',')
            r=pairs[a,b]
            if r[3]:assert abs(float(r[3])-float(d))<1e-7
            r[3]=d
    total=sum(bool(r[3]) for r in raw[1:])
    g.update(exact_calls=total,remaining_exact_calls=g['pairs']-total,
        method='OCCT distToShape. Reuse only from the previous full matrix where both placed BReps are byte identical. Any outstanding rows are certified outside adjacency and nearest-neighbor thresholds.')
    table=B/'checkpoint.csv'
    with table.open('w',newline='') as f:csv.writer(f).writerows(raw)
    prior=B/'baseline/cad'
    a0,a1=proof(prior/FULL.name),proof(FULL)
    same={k for k in a0 if a0[k]==a1[k]}
    source=read(prior/'exports/gate1_final/gate1_zero_gap_freeze_audit.json')
    g['reuse_evidence']=dict(assembly=source['assembly_sha256'],csv_sha256=source['distance_table']['sha256'],
        byte_identical_features=sorted(same),changed_or_added_features=sorted(set(a1)-same))
    carried=[x for x in source['distance_table']['shell_cross_checks'] if {x[k].partition('#')[0] for k in ('a','b')}<=same]
    proof_file=DIR/'distance_witnesses.json'
    prev=read(proof_file)
    if prev['assembly']==sha(FULL):carried.extend(prev['checks'])
    by_pair={(x['a'],x['b']):x for x in carried}
    write(proof_file,dict(assembly=sha(FULL),checks=list(by_pair.values()),
        method='Shell distances checked against individual face distances after a solid result contradicted the bounding box. Prior measurements retained for unchanged BReps only.'))
    table.replace(DIR/'pair_distances.csv')
    write(DIR/'graph.json',g)
    print('table',total,g['pairs'],flush=True)
    ledger()
if __name__=='__main__':snapshot()
