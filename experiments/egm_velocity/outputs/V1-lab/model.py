"""Check J6 combinations covering the requested excursion for three jaw openings."""
import math, subprocess as sp, sys
from pathlib import Path
D=Path(__file__).resolve().parent
def read(path):
    rows=[x.split() for x in Path(path).read_text().splitlines()]
    assert len(rows)==14
    q={name:float(v) for name,v,*_ in rows}
    assert set(q)=={f'yumi_joint_{j}_{a}' for a in 'lr' for j in range(1,8)}
    assert all(map(math.isfinite,q.values()))
    return q
q=read(sys.argv[1])
ref=read(D/'reference.txt')
assert all(abs(q[k]-ref[k])<=.10 for k in q)
inp=''.join(f'{k} {v} 0\n' for k,v in q.items())
sp.run(['build/checkpath',D/'yumi.srdf'],input=inp,text=True,check=True,timeout=15)
