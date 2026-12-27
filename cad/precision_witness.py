"""Cross-check exceptional solid distances against individual B-Rep faces."""
from precision_motion import *

def witnesses(log):
    source=sha(FULL)
    assert read(DIR/'graph.json')['assembly']==source
    pairs={}
    for line in Path(log).read_text(encoding='utf-8-sig',errors='replace').replace('\x00','').splitlines():
        if 'shell fallback ' not in line:continue
        a,b,lower_bound,raw,corrected=line.split('shell fallback ')[1].split()
        pairs[(a,b)]=(float(lower_bound),float(raw),float(corrected))
    if not pairs:return
    shapes=split(load())
    report=[]
    for (a,b),(lb,raw,d) in pairs.items():
        A,B=shapes[a],shapes[b]
        actual=lower(fitbox(A),fitbox(B))
        assert abs(actual-lb)<1e-6 and lb>0
        # An exact witness at d is sufficient to exclude any other face
        # pair whose box separation exceeds d plus numerical tolerance.
        faces=[(f,fitbox(f)) for f in A.Faces]
        other=[(f,fitbox(f)) for f in B.Faces]
        tests=0
        best=math.inf
        for i,(s,u) in enumerate(faces):
            for j,(t,v) in enumerate(other):
                if lower(u,v)>d+.0001:continue
                tests+=1
                gap,points,_=s.distToShape(t)
                if gap<best:
                    best=gap
                    p,q=points[0]
                    witness=dict(face_a=i+1,face_b=j+1,a_mm=list(p),b_mm=list(q),separation_mm=(p-q).Length)
        assert abs(best-d)<1e-5 and abs(witness['separation_mm']-d)<1e-5
        result=dict(a=a,b=b,lower_bound_mm=lb,rejected_result_mm=raw,shell_distance_mm=d,
            face_minimum_mm=best,face_pairs=len(faces)*len(other),face_tests=tests,witness=witness)
        report.append(result)
        print(result,flush=True)
    assert sha(FULL)==source
    write(DIR/'distance_witnesses.json',dict(assembly=source,checks=report,
        method='Containment rejected by positive box separation. Shell result verified by face distance and witness coordinates. Other faces excluded only when their box gap exceeds the shell result by over 0.0001 mm.'))
if __name__=='__main__':witnesses(sys.argv[1])
