"""No sockets, child processes, or GUI. Use disposable files and a fake probe."""
from pathlib import Path
from unittest.mock import Mock,patch
import io,os,tempfile,contextlib
import supervise as s

def run(case):
    with tempfile.TemporaryDirectory() as td:
        root=Path(td)
        d=root/'outputs'/'Resume'
        w=root/'work'/'resume'
        session=w/'session-testTEST'
        d.mkdir(parents=True)
        session.mkdir(parents=True)
        (session/'recorder.pid').write_text(str(os.getpid()))
        for n in ['capture.sh','recorder.py']:
            (d/n).touch()
            (session/n).touch()
        (w/'reference.txt').touch()
        proc=Mock(pid=1234,returncode=0)
        proc.poll.return_value=None
        proc.wait.side_effect=lambda **kwargs:setattr(proc.poll,'return_value',0)
        api=Mock()
        def start(args,**kw):
            assert args==[w/'build/probe','bench']
            assert kw['env']['RESUME_PROBE']=='supervised'
            (session/'probe.log').write_text('BOUND\nSTABLE\n')
            return proc
        api.Popen.side_effect=start
        api.check_output.return_value='bad model' if case=='model' else 'Entry projections mm 90.56 90.39\nPASS 574 samples'
        def accept(data):
            assert data==b'G' and (session/'consent').exists()
            order=['zero','target100','compare30','return0']
            if case=='partial':order.pop()
            with (session/'probe.log').open('a') as f:
                f.write(''.join('SETTLED '+x+'\n' for x in order)+'PASS_RELEASED\n')
        proc.stdin.write.side_effect=accept
        clock=Mock()
        clock.monotonic.side_effect=iter(range(300))
        stdin=Mock()
        stdin.isatty.return_value=True
        stdin.readline.return_value='CANCEL' if case=='deny' else 'MOVE stTEST'
        sel=Mock()
        sel.select.return_value=([] if case=='timeout' else [stdin],[],[])
        ports='\n'.join('UNCONN 0 0 192.168.125.202:'+str(port)+' 0.0.0.0:* users:((probe,pid=1234,fd=1))' for port in (6510,6511))
        with patch.multiple(s,D=d,W=w,S=session,sp=api,time=clock,sys=Mock(stdin=stdin),select=sel,
                            os=Mock(geteuid=lambda:1000,environ={}),precheck=Mock(),empty=lambda:case!='traffic',
                            free=lambda:True,command=lambda *a:ports if case!='port' else ''),patch('termios.tcflush'),contextlib.redirect_stdout(io.StringIO()):
            try:s.supervise()
            except SystemExit:assert case!='ok'
            else:assert case=='ok'
        assert api.Popen.called==(case!='traffic')
        assert proc.stdin.write.call_count==int(case in ('ok','partial'))
        assert api.run.called==(case=='ok')
        if api.Popen.called:assert proc.stdin.close.called
        print('PASS mock',case)

if __name__=='__main__':
    for name in ('traffic','port','model','deny','timeout','partial','ok'):run(name)
