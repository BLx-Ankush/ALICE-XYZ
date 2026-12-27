"""Run exact matrix calculation on a staged revision without touching public results."""
import audit_gate1_zero_gap_freeze as audit
import precision_pairs as pp
from pathlib import Path
from release_stage import B,STAGE,FULL
import shutil,sys
def prepare():
    src=STAGE/FULL.name
    audit.DIR=pp.DIR=B/'matrix'
    audit.DIR.mkdir(exist_ok=True)
    pp.FULL=src
    audit.graph(audit.load(src),source=src)
    pp.complete()
    print(audit.verify_matrix(audit.read(audit.DIR/'graph.json')),flush=True)
def publish():
    d=B/'matrix'
    g=audit.read(d/'graph.json')
    assert g['assembly']==audit.sha(FULL) and g['pairs']==g['exact_calls']
    for item in ['graph.json','pair_distances.csv']:shutil.copyfile(d/item,audit.DIR/item)
    print(audit.verify_matrix(g))
if __name__=='__main__':
    if 'publish' in sys.argv:publish()
    else:prepare()
