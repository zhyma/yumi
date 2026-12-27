"""Read tcpdump pcap from stdin. Never bind or send to a socket."""
import csv, os, struct, sys, json
from pathlib import Path
from datetime import datetime
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'proto'))
import egm_pb2 as pb
from google.protobuf.message import DecodeError

os.umask(0o077)
session=Path(__file__).resolve().parent
(session/'recorder.pid').write_text(str(os.getpid()))
print(session,flush=True)
stats={}
def parse(data):
    if len(data)<42 or data[12:14]!=b'\x08\x00' or data[23]!=17: return
    i=14+(data[14]&15)*4
    if len(data)<i+8: return
    sport,dport,length=struct.unpack('!HHH',data[i:i+6])
    a,b=data[26:30],data[30:34]
    robot,pc=bytes([192,168,125,1]),bytes([192,168,125,202])
    if (a,b)==(robot,pc): direction,port='rx',dport
    elif (a,b)==(pc,robot): direction,port='tx',sport
    else: return
    if port not in (6510,6511): return
    return ('L' if port==6510 else 'R')+'_'+direction,data[i+8:i+length]
def decode(key,buf):
    rx=key.endswith('rx')
    m=(pb.EgmRobot if rx else pb.EgmSensor).FromString(buf)
    h=m.header
    def state(name):
        v=getattr(m,name)
        return v.state if v.HasField('state') else ''
    states=[state(n) for n in ['motorState','mciState','rapidExecState']] if rx else ['']*3
    j=m.feedBack if rx else m.planned
    values=list(j.joints.joints)+list(j.externalJoints.joints[:1])
    velocity=[]
    if not rx and m.HasField('speedRef'):
        velocity=list(m.speedRef.joints.joints)+list(m.speedRef.externalJoints.joints[:1])
    return [h.seqno if h.HasField('seqno') else '', h.tm if h.HasField('tm') else '', *states,
            int(m.IsInitialized() and len(j.joints.joints)==6 and len(j.externalJoints.joints)>0),*(values+['']*7)[:7], *(velocity+['']*7)[:7]]
def capture():
    with (session/'egm.pcap').open('xb', buffering=0) as f, (session/'frames.csv').open('x',buffering=1) as c:
        def read(n):
            b=sys.stdin.buffer.read(n)
            if b: f.write(b)
            if len(b)!=n: raise EOFError
            return b
        header=read(24)
        endian,unit={b'\xd4\xc3\xb2\xa1':('<',1000),b'\xa1\xb2\xc3\xd4':('>',1000),
                     b'\x4d\x3c\xb2\xa1':('<',1),b'\xa1\xb2\x3c\x4d':('>',1)}[header[:4]]
        if struct.unpack(endian+'I',header[20:])[0]&0xffff!=1: raise ValueError('Ethernet required')
        writer=csv.writer(c)
        writer.writerow(['pc_epoch_ns','stream','delta_ms','seq','controller_ms','motor','mci','rapid','valid_layout','wire1_deg','wire2_deg','wire3_deg','wire4_deg','wire5_deg','wire6_deg','external0_deg',*[f'J{i}_deg_s' for i in range(1,8)]])
        print('PCAP READY | 仅被动抓包，保持停止。只在桌面弹窗提示时按一次 Play。',datetime.now().astimezone().isoformat(),flush=True)
        while True:
            sec,sub,n,_=struct.unpack(endian+'IIII',read(16))
            if n>1048576: raise ValueError('pcap frame too large')
            ts=sec*1000000000+sub*unit
            result=parse(read(n))
            if not result: continue
            key,buf=result
            s=stats.setdefault(key,dict(count=0,first_ns=ts,last_ns=ts,max_gap_ms=0,seq_discontinuities=0,bad=0))
            dt=(ts-s['last_ns'])/1e6
            s['max_gap_ms']=max(s['max_gap_ms'],dt)
            s['last_ns']=ts
            s['count']+=1
            try: row=decode(key,buf)
            except DecodeError: row=['']*5+[0]+['']*14
            if not row[5] or row[0]=='': s['bad']+=1
            if row[0]!='':
                if 'seq' in s and (row[0]-s['seq'])%2**32!=1: s['seq_discontinuities']+=1
                s['seq']=row[0]
            writer.writerow([ts,key,dt,*row])
            if s.get('states')!=row[2:5] or s['count']%2500==0:
                s['states']=row[2:5]
                print(ts,key,'frames',s['count'],'motor/mci/rapid',row[2:5],'seq',row[0],flush=True)
try:
    capture()
except (EOFError,KeyboardInterrupt):
    pass
finally:
    (session/'summary.json').write_text(json.dumps(stats,indent=2))
    print(stats,flush=True)
    try:
        sys.path.insert(0,str(session))
        from report import summarize
        summarize(session)
    except Exception as exc:
        print('异常汇总未完成，原始记录保留',repr(exc),flush=True)
