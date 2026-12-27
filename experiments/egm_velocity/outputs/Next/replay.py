"""Offline, no network. After the block the controller stayed in fixed-target mode."""
from pathlib import Path
import numpy as np
import csv
D=Path(__file__).resolve().parent
S=D.parents[1]/'work/cart/session-DmBE1OBL'
with (S/'frames.csv').open() as f:
    all_rows=list(csv.reader(f))[1:]
with (S/'trace.csv').open() as f:
    trace=[r for r in csv.DictReader(f) if r['phase']=='stop_inward']
out=[]
for a in 'LR':
    rows=[r for r in all_rows if r[1]==a+'_rx']
    tx=[r for r in all_rows if r[1]==a+'_tx']
    for stream in (rows,tx):
        assert all(int(r[3])==i and int(r[8])==1 for i,r in enumerate(stream))
    t=np.array([int(r[0]) for r in rows])
    q=np.array([r[9:16] for r in rows],float)
    indices=np.array([int(r[a+'_seq']) for r in trace if float(r['monotonic_s'])-float(trace[0]['monotonic_s'])>=1.05])
    start=indices[0]
    assert start==12195 and indices[-1]==12246
    assert np.max(np.abs(np.array([r[16:] for r in tx[start:]],float)))==0
    assert np.max(np.ptp(np.array([r[9:16] for r in tx[start:]],float),axis=0))==0
    ref=np.array(tx[start][9:16],float)
    for name,ids in [('observed',indices)]+[(str(d)+'s',np.arange(start,np.searchsorted(t,t[start]+round(1e9*d)))) for d in (.30,1.5,3.)]:
        span=np.ptp(q[ids],axis=0)
        error=np.max(abs(q[ids]-ref))
        assert error<.05 and ids[-1]<len(tx) and np.isfinite(span).all()
        out.append([a,name,ids[0],ids[-1],round((t[ids[-1]]-t[ids[0]])/1e9,6),span.argmax()+1,
                    round(span.max(),8),round(error,8),*[bool(span.max()<k) for k in (.015,.020,.025,.030)]])
with (D/'replay.csv').open('w') as f:
    writer=csv.writer(f)
    writer.writerow('arm window start_seq end_seq seconds peak_joint swing_deg largest_error_deg under_015 under_020 under_025 under_030'.split())
    writer.writerows(out)
for r in out: print(*r)
assert out[0][-4:]==[False,True,True,True]
assert out[1][-1] and not out[2][-1] and out[6][-1]
