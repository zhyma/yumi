"""Only invoked by the explicit, single-use field entry point."""
import os, sys, time, select, subprocess as sp, shutil, re
from pathlib import Path
from events import Events
from guard import precheck, command, check, empty, free

D=Path(__file__).resolve().parent
S=Path.cwd()
W=S.parent
def supervise():
    check(__debug__ and os.geteuid()==1000 and sys.stdin.isatty(),'operator terminal required')
    check(S.parent==(D/'../../work/next').resolve() and S.is_dir() and
          re.fullmatch('session-[a-zA-Z0-9]{8}',S.name),'unexpected session')
    precheck()
    # The recorder must see no controller traffic before the listener is started.
    begin=time.monotonic()
    while time.monotonic()-begin<30:
        check(empty(),'unexpected EGM traffic during preflight')
        time.sleep(.10)
    precheck()
    for name in ('capture.sh','recorder.py'):
        check((D/name).read_bytes()==(S/name).read_bytes(),'capture changed')
    shutil.copyfile(D/'reference.txt',S/'reference.txt')
    (S/'used').touch(exist_ok=False)
    check(free() and empty(),'unexpected existing data')
    token=S.name[-6:]
    with open(S/'probe.log','xb') as log:
        proc=sp.Popen([W/'build/probe','bench'],cwd=S,stdin=sp.PIPE,stdout=log,
                      stderr=sp.STDOUT,env=dict(os.environ,V1_LOCAL_PROBE='supervised'),
                      start_new_session=True)
        (S/'pid').write_text(str(proc.pid))
        def readlog():
            text=(S/'probe.log').read_text()
            check(proc.poll() is None and 'BLOCKED' not in text and 'EGM fault:' not in text,
                  '执行器异常，请立即按实体 Stop。'+text[-220:])
            check(not (S/'summary.json').exists() and
                  Path('/proc',(S/'recorder.pid').read_text().strip()).exists(),'抓包已结束，请停止')
            return text
        def until(tag,deadline):
            while True:
                text=readlog()
                if tag in text: return
                check(time.monotonic()<deadline,'timeout: '+tag)
                time.sleep(.05)
        def bound():
            rows=command('ss','-Huanp','( sport = :6510 or sport = :6511 )').splitlines()
            check(len(rows)==2 and all(('pid='+str(proc.pid)+',') in r for r in rows) and
                {r.split()[3] for r in rows}=={'192.168.125.202:6510','192.168.125.202:6511'},'ports')
        try:
            until('BOUND',time.monotonic()+5)
            bound()
            check(empty(),'unexpected early traffic')
            print('BOUND_VERIFIED | 现在才可按现场流程启动 EGM。核对 Ubuntu .202。80 秒内完成，否则停止。',flush=True)
            until('STABLE',time.monotonic()+90)
            stable=time.monotonic()
            result=sp.check_output([sys.executable,D/'model.py',S/'measured.txt'],cwd=W,
                                   stderr=sp.STDOUT,text=True,timeout=32)
            check('PASS 473 samples' in result,'model failed')
            (S/'model.log').write_text(result)
            bound()
            readlog()
            print('实测起点、静止及模型检查通过。每手斜上约 100 mm 后返回附近。外部事件 5/15/30 mm/s，关节上限 3.2°/s，30 档 5.1°/s。50/100 mm 定位，停稳检查 0.03°，中间自动续段。')
            print('确认手动低速、空载、无报警、人员与线缆净空、可随时实体停止。')
            import termios
            termios.tcflush(0,termios.TCIFLUSH)
            print('仅确认后 40 秒内输入 MOVE '+token+'，其他输入取消。',flush=True)
            deadline=time.monotonic()+40
            while not select.select([sys.stdin],[],[],.05)[0]:
                readlog()
                check(time.monotonic()<deadline,'confirmation timed out')
            check(sys.stdin.readline().strip()=='MOVE '+token and time.monotonic()<deadline and
                  time.monotonic()-stable<80,'authorization declined or expired')
            bound()
            readlog()
            (S/'consent').write_text(str(time.time_ns()))
            proc.stdin.write(b'G')
            proc.stdin.flush()
            ev=Events(S,proc.stdin)
            motion_deadline=time.monotonic()+53
            while True:
                text=readlog()
                check(time.monotonic()<motion_deadline,'motion timeout')
                if 'PASS_RELEASED' in text:
                    check(ev.sent==3 and text.count('SETTLED ')==7,'incomplete sequence')
                    break
                check(not select.select([sys.stdin],[],[],0)[0],'operator abort')
                ev.update(text)
                time.sleep(.002)
            print('已停稳并释放接口，请立即按示教器实体 Stop，确认 Stopped 7/7。',flush=True)
            proc.wait(timeout=95)
            check(proc.returncode==0,'unexpected exit')
            print('请核对示教器已停止。程序退出或通信中断不能证明实机停止。',flush=True)
            sp.run([sys.executable,D/'analyze.py',S],check=True)
        finally:
            proc.stdin.close()
            if proc.poll() is None:
                print('已撤销授权，立即按实体 Stop。不得重试或自动返回。',flush=True)
                proc.wait(timeout=100)

if __name__=='__main__':
    supervise()
