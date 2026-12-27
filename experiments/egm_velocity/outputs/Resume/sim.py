"""Private loopback. The child controller sees only protobuf feedback."""
import os, sys, time, tempfile, socket, shutil, subprocess as sp, threading, math, json
from pathlib import Path
import egm_pb2 as pb
import csv
D=Path(__file__).resolve().parent
W=Path.cwd()
assert __debug__ and {n for _,n in socket.if_nameindex()}=={'lo'}
test=sys.argv[1]
ok=test in ('nominal','swing','archived')
assert ok or test in ('peak','abort','wrongpose','noauth','gap')
dest=Path(tempfile.mkdtemp(prefix=test+'-',dir=W))
shutil.copyfile(W/'reference.txt',dest/'reference.txt')
ref={k:float(v) for k,v,_ in map(str.split,(W/'reference.txt').read_text().splitlines())}
if test=='archived':
    ref={k:float(v) for k,v,_ in map(str.split,(W/'../remaining-lab/reference.txt').read_text().splitlines())}
log=open(dest/'probe.log','w')
proc=sp.Popen([W/'build/probe','sim'],cwd=dest,
              stdin=sp.PIPE,stdout=log,stderr=sp.STDOUT)
fast=threading.Event()
go=threading.Event()
done=threading.Event()
fault=threading.Event()
rows=[[],[]]
errors=[]
def peer(a):
    try:
        fixed=None;trigger=None;finished=False
        q=[ref[f'yumi_joint_{i}_{("l","r")[a]}'] for i in range(1,8)]
        if test=='wrongpose' and a==0:q[0]+=.6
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
                    assert max(map(abs,v))<=5.100001
                    assert max(abs(x-y) for x,y in zip(plan,initial))<21
                    rows[a].append((time.monotonic(),v[0],plan[0]-initial[0],v,plan.copy(),q.copy(),seq))
                    if max(map(abs,v))>4.4:fast.set()
                    if a==1 and fast.is_set() and test=='gap' and not fault.is_set():
                        fault.set()
                        seq+=1
                    # Inject only at the intermediate stop. Once the return
                    # resumes, never reapply that position at the final stop.
                    if fixed is not None and any(v):finished=True
                    if a==0 and fast.is_set() and not finished and test in ('swing','peak') and not any(v):
                        if fixed is None:fixed=plan.copy();trigger=start
                        age=start-trigger
                        if age>.25:
                            q=fixed.copy()
                            if test=='swing':q[6]+=.021*math.cos(5.6*age)
                            elif age>1.9:q[6]+=.052*math.sin(30*age)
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
            if test=='noauth':
                proc.stdin.close()
            else:
                with (dest/'model.log').open('w') as model:
                    sp.run([sys.executable,D/'model.py',dest/'measured.txt'],stdout=model,stderr=sp.STDOUT,check=True,timeout=32)
                assert 'PASS 574 samples' in (dest/'model.log').read_text()
                proc.stdin.write(b'G');proc.stdin.flush()
            go.set()
        if test=='abort' and fast.is_set() and not abort:
            proc.stdin.close();abort=True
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
    assert [x for x in s.splitlines() if x.startswith('SETTLED ')]==[
        'SETTLED zero','SETTLED target100','SETTLED compare30','SETTLED return0'],s
    with (dest/'trace.csv').open() as f:trace=list(csv.DictReader(f))
    phases=list(dict.fromkeys(r['phase'] for r in trace))
    assert [k for k in phases if '_' not in k]==['target100','compare30','return0'],phases
    assert 'ARM ' not in s and 'target50' not in s
    stats={'source':'simulation','elapsed_s':float(trace[-1]['monotonic_s'])-float(trace[0]['monotonic_s']),'arms':{}}
    for arm,r in zip('LR',rows):
        wire={x[6]:x for x in r}
        idx=lambda phase:[int(x[arm+'_seq']) for x in trace if x['phase']==phase]
        lo,hi=min(idx('compare30')),max(idx('brake_compare30'))
        assert max(max(map(abs,x[3])) for x in r)>4.4
        for x in r:
            if max(map(abs,x[3]))>3.200001:assert lo<=x[6]<=hi
        data={'start_mm':float(trace[0][arm+'_s'])}
        for tag in ['target100','compare30','return0']:
            pts=[]
            for mode in ['fixed','echo']:
                ns=idx(mode+'_'+tag)
                hold=[wire[i] for i in range(min(ns)+2,max(ns)-1)]
                assert len(hold)>40 and all(not any(x[3]) for x in hold)
                if mode=='fixed':assert all(x[4]==hold[0][4] for x in hold)
                else:assert all(max(abs(u-v) for u,v in zip(x[4],x[5]))<1.e-8 for x in hold)
                angles=[x[5] for x in hold];pts.extend(angles)
                if tag=='compare30':
                    assert len(hold)>320
                    data[mode+'_ptp_deg']=[max(z)-min(z) for z in zip(*angles)]
                    if test=='swing' and arm=='L':assert .040<data[mode+'_ptp_deg'][6]<.043
            assert max(max(z)-min(z) for z in zip(*pts))<.1
            last=[x for x in trace if x['phase']=='echo_'+tag][-1]
            if tag=='compare30':
                data['stop_mm']=float(last[arm+'_s'])
                assert 56<data['stop_mm']<67
            else:
                g=100 if tag=='target100' else 0
                err=math.dist([float(last[arm+'_d'+k]) for k in 'xyz'],[0,(.8 if arm=='L' else -.8)*g,.6*g])
                assert err<1
                data[tag+'_error_mm']=err
        stats['arms'][arm]=data
    (dest/'metrics.json').write_text(json.dumps(stats,indent=2,allow_nan=False))
else:
    assert proc.returncode==1 and 'BLOCKED' in s and 'PASS_RELEASED' not in s and 'TARGET return0' not in s,s
    assert {'peak':'hold swing','gap':'feedback gap','abort':'supervisor lost','wrongpose':'unexpected start pose','noauth':'supervisor lost'}[test] in s,s
    if test in ('noauth','wrongpose'):assert not any(rows)
    else:assert fast.is_set()
print('PASS',test,dest.name,flush=True)
