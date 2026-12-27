"""Private loopback. The child controller sees only protobuf feedback."""
import os, sys, time, tempfile, socket, shutil, subprocess as sp, threading, math, json
from pathlib import Path
import egm_pb2 as pb
from events import Events
D=Path(__file__).resolve().parent
W=Path.cwd()
assert __debug__ and {n for _,n in socket.if_nameindex()}=={'lo'}
test=sys.argv[1]
ok=test in ('nominal','early_edge','late_edge','mild')
assert ok or test in ('right_swing','fast_missing','swing','slow_swing','missing','duplicate','fast_abort','stall','lost','freeze','drift','gap','abort','noauth','invalid','wrongpose','lag')
dest=Path(tempfile.mkdtemp(prefix=test+'-',dir=W))
shutil.copyfile(D/'reference.txt',dest/'reference.txt')
ref={k:float(v) for k,v,_ in map(str.split,(D/'reference.txt').read_text().splitlines())}
log=open(dest/'probe.log','w')
proc=sp.Popen([W/'build/probe','stall' if test=='stall' else 'sim'],cwd=dest,
              stdin=sp.PIPE,stdout=log,stderr=sp.STDOUT)
events=Events(dest,proc.stdin,test=test)
go=threading.Event()
done=threading.Event()
fault=threading.Event()
rows=[[],[]]
errors=[]
def peer(a):
    try:
        fixed=None;trigger=None
        q=[ref[f'yumi_joint_{i}_{("l","r")[a]}'] for i in range(1,8)]
        if test=='wrongpose' and a==0:q[0]+=.2
        initial=q.copy()
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        sock.bind(('127.0.0.1',0)); sock.settimeout(.014 if ok else .002)
        # The simulator can send bootstrap feedback before the probe has bound its ports.
        # Establish the mapping once, then verify every paired packet during normal runs.
        offset=None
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
                if ok:
                    if offset is None:offset=seq-out.header.seqno
                    assert out.header.seqno+offset==seq,(seq,out.header.seqno,offset)
                plan=list(out.planned.joints.joints)+list(out.planned.externalJoints.joints)
                v=list(out.speedRef.joints.joints)+list(out.speedRef.externalJoints.joints)
                assert len(plan)==7 and (len(v)==7 if out.HasField('speedRef') else not v)
                assert go.is_set() or not v
                if v:
                    assert max(map(abs,v))<=(5.100001 if events.sent==2 and abs(plan[0]-initial[0])>7 or events.sent==3 else 3.200001) and max(abs(x-y) for x,y in zip(plan,initial))<21
                    rows[a].append((time.monotonic(),v[0],plan[0]-initial[0],v,plan.copy(),q.copy(),seq))
                    if test in ('swing','right_swing','slow_swing','mild') and a==int(test=='right_swing') and events.sent==1 and not any(v):
                        if fixed is None:fixed=plan.copy();trigger=start
                        age=start-trigger
                        if age>.98:
                            q=fixed.copy()
                            if test=='slow_swing':q[6]+=.021*math.cos((age-.98)*5.6)
                            else:q[6]+=(.011 if test=='mild' else .017)*math.sin((age-.98)*30)
                            done.wait(max(0,.004032-(time.monotonic()-start)))
                            continue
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
    limit=time.monotonic()+85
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
        if go.is_set() and not abort and not proc.stdin.closed:events.update(path.read_text())
        fast_abort=test=='fast_abort' and any(abs(x[1])>4.55 for x in rows[0])
        if ((fault.is_set() and test=='abort') or fast_abort) and not abort:
            proc.stdin.close(); abort=True
        time.sleep(.002)
finally:
    if proc.poll() is None: proc.kill();proc.wait()
    done.set()
    for t in threads:t.join()
    log.close()
assert not errors,errors
s=path.read_text()
if ok:
    assert proc.returncode==0 and 'PASS_RELEASED' in s and s.count('SETTLED')==7 and events.sent==3,s
    for r in rows:
        assert max(abs(x[1]) for x in r)>4.4
        assert all(max(map(abs,x[3]))<1e-8 for x in r[-40:])
        assert all(max(x[3][j] for x in r)>.01 and min(x[3][j] for x in r)<-.01 for j in range(7))
        assert all(max(map(abs,x[3]))<=5.1 for x in r)
    import csv
    with (dest/'trace.csv').open() as f:trace=list(csv.DictReader(f))
    for a,r in zip('LR',rows):
        wire={x[6]:x for x in r}
        bounds=[int(b[a+'_seq']) for b in trace if b['phase'] in ('event30','brake_event30')]
        for seq,x in wire.items():
            if max(map(abs,x[3]))>3.200001:assert min(bounds)<seq<max(bounds)
        for tag in ['event5','event15','event30','target50','target100','return0']:
            for mode in ['fixed','echo']:
                idx=[int(b[a+'_seq']) for b in trace if b['phase']==mode+'_'+tag]
                hold=[wire[i] for i in range(min(idx)+2,max(idx)-1)]
                assert len(hold)>40 and all(not any(x[3]) for x in hold)
                if mode=='fixed':assert all(x[4]==hold[0][4] for x in hold)
                else:assert all(max(abs(u-v) for u,v in zip(x[4],x[5]))<1.e-8 for x in hold)
    sp.run([sys.executable,D/'analyze.py',dest],check=True)
else:
    assert proc.returncode==1 and 'BLOCKED' in s and 'PASS_RELEASED' not in s,s
    assert 'TARGET return0' not in s,s
    if test in ('noauth','wrongpose'):assert not any(rows),s
    else: assert fault.is_set(),s
    if test in ('abort','gap','stall','lag','freeze','fast_abort','missing','duplicate','slow_swing','swing','right_swing','fast_missing'):
        assert len(rows[1])>30 and all(max(map(abs,x[3]))<1e-8 for x in rows[1][-30:]),s
    expected={'lost':'feedback timeout','stall':'driver interlock','drift':'following-error','gap':'driver interlock','abort':'supervisor lost',
              'invalid':'invalid feedback','wrongpose':'unexpected start pose','noauth':'supervisor lost','missing':'missing event',
              'right_swing':'hold swing','fast_missing':'missing event','duplicate':'supervisor abort','fast_abort':'supervisor lost','swing':'hold swing','slow_swing':'hold swing'}
    if test in ('freeze','lag'): assert any(k in s for k in ('tracking gate','driver interlock','arm mismatch','no progress','event progress')),s
    else:assert expected[test] in s,s
    if test in ('swing','right_swing','slow_swing','duplicate','missing'):assert 'ARM event15' not in s,s
print('PASS',test, dest.name, 'speed frames',*[len(r) for r in rows],flush=True)
