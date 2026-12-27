"""Exercise the Python pose gate without spawning a process."""
import runpy, sys, tempfile
from pathlib import Path
from unittest.mock import patch
from model import W, read

model=Path(__file__).with_name('model.py')
q=read(W/'reference.txt')
with tempfile.TemporaryDirectory() as root:
    p=Path(root)/'pose.txt'
    for delta in (.499,-.499,.501,-.501):
        changed=dict(q)
        changed['yumi_joint_3_l']+=delta
        p.write_text(''.join(f'{name} {value} 0\n' for name,value in changed.items()))
        with patch.object(sys,'argv',[str(model),str(p)]),patch('subprocess.run') as run:
            try:runpy.run_path(str(model),run_name='__main__')
            except SystemExit as exc:assert abs(delta)>.5 and str(exc)=='unexpected Round 2 start pose'
            assert run.call_count==int(abs(delta)<.5)
            print('PASS pose',delta,'forwarded to model' if run.called else 'rejected')
