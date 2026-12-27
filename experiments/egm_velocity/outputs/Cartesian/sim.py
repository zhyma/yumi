"""Private loopback. The child controller sees only protobuf feedback."""
import os, sys, time, tempfile, socket, shutil, subprocess as sp, threading, math, json
from pathlib import Path
import egm_pb2 as pb
D=Path(__file__).resolve().parent
W=Path.cwd()
assert __debug__ and {n for _,n in socket.if_nameindex()}=={'lo'}
test=sys.argv[1]
assert test in ('nominal','stall','lost','freeze','drift','gap','abort','noauth','invalid','wrongpose','lag')
dest=Path(tempfile.mkdtemp(prefix=test+'-',dir=W))
shutil.copyfile(D/'reference.txt',dest/'reference.txt')
ref={k:float(v) for k,v,_ in map(str.split,(D/'reference.txt').read_text().splitlines())}
log=open(dest/'probe.log','w')
proc=sp.Popen([W/'build/probe','stall' if test=='stall' else 'sim'],cwd=dest,
              stdin=sp.PIPE,stdout=log,stderr=sp.STDOUT)
go=threading.Event()
done=threading.Event()
fault=threading.Event()
rows=[[],[]]
errors=[]
def peer(a):
    try:
        q=[ref[f'yumi_joint_{i}_{("l","r")[a]}'] for i in range(1,8)]
        if test=='wrongpose' and a==0:q[0]+=.2
        initial=q.copy()
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1',0)); sock.settimeout(.002)
        m=pb.EgmRobot()
        m.header.mtype=pb.EgmHeader.MSGTYPE_DATA
        m.motorState.state=pb.EgmMotorState.MOTORS_ON
        m.mciState.state=pb.EgmMCIState.MCI_RUNNING
        m.rapidExecState.state=pb.EgmRapidCtrlExecState.RAPID_RUNNING
        seq=0
        while not done.is_set():
            start=time.monotonic()
            seq+=1
            if fault.is_set() and a==1:
                if test=='lost':break
                if test=='drift':q[0]=initial[0]+1.0
                if test=='invalid':q[1]=math.nan
            m.header.seqno=seq
            m.feedBack.joints.joints[:]=q[:6]
            m.feedBack.externalJoints.joints[:]=q[6:]
            sock.sendto(m.SerializeToString(),('127.0.0.1',26510+a))
            try: raw,_=sock.recvfrom(8192)
            except socket.timeout: pass
            else:
                out=pb.EgmSensor.FromString(raw)
                plan=list(out.planned.joints.joints)+list(out.planned.externalJoints.joints)
                v=list(out.speedRef.joints.joints)+list(out.speedRef.externalJoints.joints)
                assert len(plan)==7 and (len(v)==7 if out.HasField('speedRef') else not v)
                assert go.is_set() or not v
                if v:
                    assert max(map(abs,v))<=3.200001 and max(abs(x-y) for x,y in zip(plan,initial))<21
                    rows[a].append((time.monotonic(),v[0],plan[0]-initial[0],v))
                    if a==1 and abs(v[0])>.6 and not fault.is_set():
                        fault.set()
                        if test=='gap':seq+=1
                if not (test=='freeze' and a==1):
                    if test=='lag':
                        q=[x+.020*(y-x) for x,y in zip(q,plan)]
                    else:
                        # Approximate 16 ms response to the received plan, without real dynamics.
                        q=[x+.25*(y-x) for x,y in zip(q,plan)]
            done.wait(max(0,.004032-(time.monotonic()-start)))
    except BaseException as exc:
        errors.append(exc)
        done.set()
threads=[threading.Thread(target=peer,args=(a,)) for a in (0,1)]
for t in threads:t.start()
try:
    path=dest/'probe.log'
    limit=time.monotonic()+60
    abort=False
    while proc.poll() is None:
        assert time.monotonic()<limit,path.read_text()
        if errors:raise errors[0]
        if not go.is_set() and 'STABLE' in path.read_text():
            if test=='noauth':
                proc.stdin.close()
            else:
                if test=='nominal':
                    sp.run([sys.executable,D/'model.py',dest/'measured.txt'],stdout=log,stderr=log,check=True)
                proc.stdin.write(b'G');proc.stdin.flush()
            go.set()
        if fault.is_set() and test=='abort' and not abort:
            proc.stdin.close(); abort=True
        time.sleep(.01)
finally:
    if proc.poll() is None: proc.kill();proc.wait()
    done.set()
    for t in threads:t.join()
    log.close()
assert not errors,errors
s=path.read_text()
if test=='nominal':
    assert proc.returncode==0 and 'PASS_RELEASED' in s and s.count('SETTLED')==2,s
    for r in rows:
        assert max(x[1] for x in r)>.98 and min(x[1] for x in r)<-1.
        assert all(max(map(abs,x[3]))<1e-8 for x in r[-40:])
        assert all(max(x[3][j] for x in r)>.01 and min(x[3][j] for x in r)<-.01 for j in range(7))
    sp.run([sys.executable,D/'analyze.py',dest],check=True)
else:
    assert proc.returncode==1 and 'BLOCKED' in s and 'BEGIN inward' not in s and 'PASS_RELEASED' not in s,s
    if test in ('noauth','wrongpose'):assert not any(rows),s
    else: assert fault.is_set(),s
    if test in ('abort','gap','stall','lag','freeze'):
        assert len(rows[1])>30 and all(max(map(abs,x[3]))<1e-8 for x in rows[1][-30:]),s
        assert max(abs(x[2]) for x in rows[1])<2.2
    expected={'lost':'feedback timeout','stall':'driver interlock','freeze':'tracking gate',
              'drift':'following-error','gap':'driver interlock','abort':'supervisor lost',
              'invalid':'invalid feedback','wrongpose':'unexpected start pose',
              'lag':'tracking gate','noauth':'supervisor lost'}
    if test in ('freeze','lag'): assert any(k in s for k in ('tracking gate','driver interlock','arm mismatch')),s
    else:assert expected[test] in s,s
print('PASS',test, dest.name, 'speed frames',*[len(r) for r in rows],flush=True)
