"""Provisional reference only. Never rebase the robot or overwrite the live baseline."""
import numpy as np,csv
from pathlib import Path
D=Path(__file__).resolve().parent
with (D.parents[1]/'work/cart/session-DmBE1OBL/frames.csv').open() as f:
    rows=list(csv.reader(f))[1:]
lines=[]
for a in 'LR':
    stopped=[r for r in rows if r[1]==a+'_rx' and r[7]=='1']
    assert len(stopped)>=15 and int(stopped[-1][3])==14607
    q=np.median(np.array([r[9:16] for r in stopped[-15:]],float),axis=0)
    lines.extend(f'yumi_joint_{i}_{a.lower()} {v:.14f} 0\n' for i,v in enumerate(q,1))
with (D/'reference.txt').open('x') as f:f.writelines(lines)
