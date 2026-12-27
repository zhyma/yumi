"""Archived zero only, never substitute a new start automatically."""
from pathlib import Path
import math
S=Path(__file__).resolve().parents[2]/'work/next/session-EMorKiOx/trace.csv'
import csv
with S.open() as f:r=next(csv.DictReader(f))
assert r['phase']=='brake_zero' and r['L_seq']==r['R_seq']=='9525'
ref=[(f'yumi_joint_{j}_{a.lower()}',float(r[f'{a}_J{j}'])) for a in 'LR' for j in range(1,8)]
Path('reference.txt').write_text(''.join(f'{k} {v:.12f} 0\n' for k,v in ref))
