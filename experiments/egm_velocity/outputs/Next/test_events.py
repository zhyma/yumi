"""No robot, no sockets, no timers. Exercise the supervisor's pipe protocol."""
from events import Events
from unittest.mock import patch
from io import BytesIO
from tempfile import TemporaryDirectory
from pathlib import Path

def test():
    with TemporaryDirectory() as tmp, patch('events.time.monotonic_ns') as clock:
        pipe=BytesIO()
        ev=Events(tmp,pipe,test='early_edge')
        log='STABLE\n'
        ev.update(log)
        assert not pipe.getvalue()
        for i,(phase,code,start,_) in enumerate(ev.schedule):
            ns=10000000000*(i+1)
            log+=f'ARM {phase} {ns}\n'
            clock.return_value=ns+start*1000000-1
            ev.update(log)
            assert ev.sent==i
            clock.return_value+=1
            ev.update(log)
            ev.update(log)
            assert pipe.getvalue()==b'ABC'[:i+1]
        assert len((Path(tmp)/'events.csv').read_text().splitlines())==4
        for bad,exc in [('ARM event15 100\n',RuntimeError),('ARM event5 100\nARM event5 100\n',RuntimeError),('ARM event5 100\n',TimeoutError)]:
            pipe=BytesIO()
            ev=Events(tmp,pipe)
            try:ev.update(bad)
            except exc:pass
            else:raise AssertionError(bad)
            assert not pipe.getvalue()
    print('PASS: no event before arm, one brake per segment, reject wrong order, duplicate and late markers')
if __name__=='__main__':test()
