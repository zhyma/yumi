"""Private loopback. The child controller sees only protobuf feedback."""
import os, sys, time, tempfile, socket, shutil, subprocess as sp, threading, math, json
from pathlib import Path
import egm_pb2 as pb
import csv
from updates import Updates
D=Path(__file__).resolve().parent
W=Path.cwd()
assert __debug__ and {n for _,n in socket.if_nameindex()}=={'lo'}
test=sys.argv[1]
ok=test in ('nominal','edges','swing')
idle_tests=('idle_under','idle_wide','idle_wait','idle_over')
assert ok or test in ('peak','abort','wrongpose','noauth','gap','duplicate','missing','early','late','rotation',*idle_tests)
dest=Path(tempfile.mkdtemp(prefix=test+'-',dir=W))
shutil.copyfile(W/'reference.txt',dest/'reference.txt')
ref={k:float(v) for k,v,_ in map(str.split,(W/'reference.txt').read_text().splitlines())}
log=open(dest/'probe.log','w')
proc=sp.Popen([W/'build/probe','sim'],cwd=dest,
              stdin=sp.PIPE,stdout=log,stderr=sp.STDOUT)
updates=Updates(dest,proc.stdin,test)
moving=threading.Event()
go=threading.Event()
done=threading.Event()
fault=threading.Event()
waiting=threading.Event()
rows=[[],[]]
errors=[]
def peer(a):
    try:
        fixed=None;trigger=None
        q=[ref[f'yumi_joint_{i}_{("l","r")[a]}'] for i in range(1,8)]
        if test=='wrongpose' and a==0:q[0]+=.51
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
            m.header.seqno=seq
            if a==0 and test in idle_tests:
                amplitude=.0443 if test=='idle_under' else .251 if test=='idle_over' else .249
                positive=(seq//80)%2
                q[2]=initial[2]+(amplitude if positive else -amplitude)
                if waiting.is_set():q[2]=initial[2]+.501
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
                    assert max(map(abs,v))<=3.200001
                    assert max(abs(x-y) for x,y in zip(plan,initial))<11
                    rows[a].append((time.monotonic(),v[0],plan[0]-initial[0],v,plan.copy(),q.copy(),seq))
                    if max(map(abs,v))>.8:moving.set()
                    if a==1 and moving.is_set() and test=='gap' and not fault.is_set():
                        fault.set()
                        seq+=1
                    if a==0 and updates.sent==2 and test in ('swing','peak','rotation') and not any(v) and abs(plan[0]-initial[0])<.15:
                        if fixed is None:fixed=plan.copy();trigger=start
                        age=start-trigger
                        if age>.25:
                            q=fixed.copy()
                            if test=='swing':q[6]+=.021*math.cos(5.6*age)
                            elif age>1.6 and test=='rotation':q[5]+=.255*math.sin(30*age)
                            elif age>1.6:
                                # Exercise the joint range separately from the 0.25 deg
                                # planned orientation limit, with both checks enabled.
                                q[5]+=.24 if age<1.75 else 0 if age<1.9 else -.24 if age<2.05 else -.265
                            done.wait(max(0,.004032-(time.monotonic()-start)))
                            continue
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
            if test=='idle_wait':
                waiting.set()
                time.sleep(.002)
                continue
            if test in ('noauth','idle_under','idle_wide'):
                proc.stdin.close()
            else:
                # A model check is required for each live pose. Simulation
                # uses the already checked build fixture, with no new pose.
                assert (W/'reference.txt').read_bytes()==(dest/'reference.txt').read_bytes()
                proc.stdin.write(b'G');proc.stdin.flush()
            go.set()
        if test=='abort' and moving.is_set() and not abort:
            proc.stdin.close();abort=True
        if go.is_set() and not proc.stdin.closed and 'BLOCKED' not in path.read_text():
            updates.tick(path.read_text())
        time.sleep(.002)
finally:
    if proc.poll() is None: proc.kill();proc.wait()
    done.set()
    for t in threads:t.join()
    log.close()
assert not errors,errors
s=path.read_text()
if ok:
    assert proc.returncode==0 and 'PASS_RELEASED' in s and 'BLOCKED' not in s,s
    assert updates.sent==2
    from analyze import analyze
    metrics=analyze(dest)
    assert all(x["speed_check"] and x["return_error_mm"]<1 and x["stationary_drift_mm"]<1 for x in metrics["arms"].values()),metrics
    with (dest/'trace.csv').open() as f:trace=list(csv.DictReader(f))
    for a,r in zip('LR',rows):
        for tag in ('fixed','echo','left','right'):
            idx=[int(x[a+'_seq']) for x in trace if x['phase']==tag]
            seqs=[v for v in r if min(idx)+3<v[6]<max(idx)-3]
            assert len(seqs)>40
            if tag in ('fixed','echo') or (tag=='left' and a=='R') or (tag=='right' and a=='L'):
                assert all(not any(v[3]) for v in seqs),tag
            if tag=='fixed':assert all(v[4]==seqs[0][4] for v in seqs)
            if tag=='echo':assert all(max(abs(x-y) for x,y in zip(v[4],v[5]))<1e-8 for v in seqs)
    if test=='swing':assert .04<metrics['arms']['L']['echo_ptp_deg'][6]<.043
elif test in idle_tests:
    assert proc.returncode==1 and not any(rows) and 'PASS_RELEASED' not in s,s
    assert ('STABLE' in s)==(test!='idle_over'),s
    expected={'idle_wait':'unexpected start pose','idle_over':'standstill failed'}.get(test,'supervisor lost')
    assert 'BLOCKED '+expected in s,s
else:
    assert proc.returncode==1 and 'BLOCKED' in s and 'PASS_RELEASED' not in s,s
    assert {'rotation':'BLOCKED rotation','peak':'hold swing','gap':'feedback gap','abort':'supervisor lost','wrongpose':'unexpected start pose',
            'noauth':'supervisor lost','duplicate':'supervisor abort','missing':'missing update',
            'early':'speed update window','late':'missing update'}[test] in s,s
    if test in ('noauth','wrongpose'):assert not any(rows)
    else:assert moving.is_set()
print('PASS',test,dest.name,flush=True)
