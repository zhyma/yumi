"""Verify wire fields and compare first observed changes using PC timestamps."""
from pathlib import Path
import struct,sys, numpy as np
W=Path(__file__).resolve().parents[1]/'work/round2-050'
sys.path.insert(0,str(W/'proto'))
import egm_pb2 as pb
for d in [W.parent/'egm-sequence/session-b3C3Bu0Y',W/'session-VQoGJBzw']:
 r=[[],[]];v=[[],[]]
 with open(d/'egm.pcap','rb') as f:
  assert f.read(24)[:4]==bytes.fromhex('d4c3b2a1')
  while h:=f.read(16):
   sec,us,n,_=struct.unpack('<IIII',h);buf=f.read(n)
   udp=14+(buf[14]&15)*4
   sport,dport=struct.unpack('!HH',buf[udp:udp+4]);data=buf[udp+8:]
   if dport in [6510,6511]:
    m=pb.EgmRobot.FromString(data)
    r[dport-6510].append([sec+us*1e-6,*m.feedBack.joints.joints,*m.feedBack.externalJoints.joints[:1],*m.planned.joints.joints,*m.planned.externalJoints.joints[:1]])
   elif sport in [6510,6511]:
    m=pb.EgmSensor.FromString(data)
    v[sport-6510].append([sec+us*1e-6,float(m.HasField('speedRef')),max([abs(x) for x in list(m.speedRef.joints.joints)+list(m.speedRef.externalJoints.joints)]+[0]),*m.planned.joints.joints,*m.planned.externalJoints.joints[:1]])
 for a in (0,1):
  y,x=np.array(r[a]),np.array(v[a])
  print(d.name,a,x.shape,y.shape,'speedref fields',sum(x[:,1]),'nonzero',sum(x[:,2]>0))
  if not sum(x[:,1]):continue
  i=np.where(x[:,2]>1e-7)[0][0]
  t0=x[i,0]; print('first v',x[i,2],i)
  for name,t,z in [('sent',x[:,0],x[:,3:]),('planned',y[:,0],y[:,8:]),('measured',y[:,0],y[:,1:8])]:
   st=(t>=t0-.4)&(t<t0)
   change=np.max(abs(z-np.median(z[st],axis=0)),axis=1)
   print(name, 'idle max',max(change[st]),'example .0005/.001/.003/.01 deg',[(t[np.where((t>=t0)&(np.convolve((change>=threshold).astype(int),np.ones(3),mode='full')[2:]==3))[0][0]]-t0)*1000 for threshold in [.0005,.001,.003,.01]])
