"""Use the original task zero. Only sim.py and offline model tests use a pose fixture."""
import csv
from pathlib import Path
import numpy as np
D=Path(__file__).resolve().parent
S=D.parents[1]/'work/next/session-EMorKiOx'
with (S/'trace.csv').open() as f:
    start=next(csv.DictReader(f))
assert start['phase']=='brake_zero' and start['L_seq']==start['R_seq']=='9525'
with (S/'frames.csv').open() as f:
    frames=list(csv.DictReader(f))
keys=[f'wire{i}_deg' for i in range(1,7)]+['external0_deg']
home=[]
for a in 'LR':
    rx=[r for r in frames if r['stream']==a+'_rx']
    assert len(rx)==17900 and all(int(r['seq'])==i and r['valid_layout']=='1' for i,r in enumerate(rx))
    q=np.array([[float(r[k]) for k in keys] for r in rx])
    assert np.isfinite(q).all()
    assert max(abs(q[9525]-[float(start[f'{a}_J{j}']) for j in range(1,8)]))<1e-6
    home.extend(q[9525])
def fmt(q):
    return ''.join(f"yumi_joint_{i%7+1}_{'lr'[i//7]} {x:.15g} 0\n" for i,x in enumerate(q))
Path('home.txt').write_text(fmt(home))
Path('anchor.hpp').write_text('#pragma once\n#include <array>\ninline constexpr std::array<double,14> original_home{'+','.join(f'{x:.17g}' for x in np.deg2rad(home))+'};\n')
# This separate recording is for simulation only.
source=D.parents[1]/'work/remaining-lab/session-bpZWvs4t'
assert 'BLOCKED unexpected start pose' in (source/'probe.log').read_text() and not (source/'consent').exists()
with (source/'frames.csv').open() as f: raw=list(csv.reader(f))[1:]
observed=[]
for a in 'LR':
    q=np.array([r[9:16] for r in raw if r[1]==a+'_rx'],float)
    assert len(q)>1000 and np.ptp(q,axis=0).max()<.01
    observed.extend(np.median(q[-15:],axis=0))
Path('reference.txt').write_text(fmt(observed))
