"""Check measured stopped posture against the provisional zero and Round 2 trajectories."""
from pathlib import Path
import math, subprocess as sp, sys

D=Path(__file__).resolve().parent
W=D.parents[1]/'work/round2-050'
def read(p):
    rows=[x.split() for x in p.read_text().splitlines()]
    values={name:float(q) for name,q,_ in rows}
    if len(rows)!=14 or set(values)!={f'yumi_joint_{j}_{a}' for a in 'lr' for j in range(1,8)} or not all(map(math.isfinite,values.values())):
        raise ValueError('invalid measured angles')
    return values

if __name__=='__main__':
    q=read(Path(sys.argv[1]))
    reference=read(W/'reference.txt')
    if any(abs(q[k]-reference[k])>.5 for k in q):
        raise SystemExit('unexpected Round 2 start pose')
    sp.run([W/'build/checkpath',D/'yumi.srdf'],cwd=W,text=True,check=True,timeout=27,
           input=''.join(f'{k} {v} 0\n' for k,v in q.items()))
