"""Only invoked by the explicit, single-use field entry point."""
import os, sys, time, select, subprocess as sp, shutil, re
from pathlib import Path
from updates import Updates
from report import summarize
from guard import precheck, command, check, empty, free

D=Path(__file__).resolve().parent
S=Path.cwd()
W=S.parent
def supervise():
    check(__debug__ and os.geteuid()==1000 and sys.stdin.isatty(),'operator terminal required')
    check(S.parent==(D/'../../work/round2-050').resolve() and S.is_dir() and
          re.fullmatch('session-[a-zA-Z0-9]{8}',S.name),'unexpected session')
    precheck()
    # The recorder must see no controller traffic before the listener is started.
    begin=time.monotonic()
    while time.monotonic()-begin<30:
        check(empty(),'unexpected EGM traffic during preflight')
        time.sleep(.10)
    precheck()
    for name in ('capture.sh','recorder.py','report.py'):
        check((D/name).read_bytes()==(S/name).read_bytes(),'capture changed')
    shutil.copyfile(W/'reference.txt',S/'reference.txt')
    (S/'used').touch(exist_ok=False)
    check(free() and empty(),'unexpected existing data')
    token=S.name[-6:]
    with open(S/'probe.log','xb') as log:
        proc=sp.Popen([W/'build/probe','bench'],cwd=S,stdin=sp.PIPE,stdout=log,
                      stderr=sp.STDOUT,env=dict(os.environ,ROUND2_PROBE='supervised'),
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
            print('BOUND_VERIFIED | 等待桌面弹窗，未见提示请保持停止。',flush=True)
            until('STABLE',time.monotonic()+90)
            stable=time.monotonic()
            result=sp.check_output([sys.executable,D/'model.py',S/'measured.txt'],cwd=W,
                                   stderr=sp.STDOUT,text=True,timeout=32)
            check('PASS Round2 samples 10035 ' in result,'model failed')
            (S/'model.log').write_text(result)
            if (S/'frames.csv').exists():
                print('授权前采集摘要，等待期间继续采样。',flush=True)
                snapshot=S/'before-consent'
                snapshot.mkdir()
                summarize(S,snapshot)
            bound()
            readlog()
            print('第二轮静止与模型检查通过。约 31 秒，左右臂轮流沿 +X 各走 24 mm，异速向外展开约 29 / 29 mm，换速并转为上升 24 / 21 mm，沿各自路径折返。')
            print('最高指令 10 mm/s，单轴 3.2°/s，起点、静止与运动后停稳 0.5°，回位 1 mm。三项自动连续执行，无需再次按 Play。')
            print(next(line for line in result.splitlines() if line.startswith('PASS Round2 samples')))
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
            check(not (S/'consent').exists(),'previous authorization')
            (S/'consent').write_text(str(time.time_ns()))
            updates=Updates(S,proc.stdin)
            proc.stdin.write(b'G')
            proc.stdin.flush()
            motion_deadline=time.monotonic()+38
            while True:
                text=readlog()
                check(time.monotonic()<motion_deadline,'motion timeout')
                if 'PASS_RELEASED' in text:
                    check(updates.sent==2 and re.findall(r'^ACCEPT ([ST]) ',text,re.M)==['S','T'],'updates incomplete')
                    check([r for r in text.splitlines() if r.startswith('SETTLED ')]==
                          ['SETTLED zero','SETTLED return0'],
                          'incomplete sequence')
                    break
                check(not select.select([sys.stdin],[],[],0)[0],'operator abort')
                updates.tick(text)
                time.sleep(.002)
            print('已停稳并释放接口，请立即按示教器实体 Stop，确认 Stopped 7/7。',flush=True)
            proc.wait(timeout=95)
            check(proc.returncode==0,'unexpected exit')
            print('请核对示教器已停止。程序退出或通信中断不能证明实机停止。',flush=True)
            sp.run([sys.executable,D/'analyze.py',S],check=True)
        except BaseException:
            print('本轮中止，请立即按示教器实体 Stop，确认 Stopped 7/7。禁止再次按 Play。',flush=True)
            raise
        finally:
            proc.stdin.close()
            if proc.poll() is None:
                proc.wait(timeout=100)

if __name__=='__main__':
    supervise()
