"""Offline comparison using PC capture timestamps for both directions."""
import numpy as np,csv,json,sys,re
from pathlib import Path
from scipy.optimize import minimize_scalar
from scipy.interpolate import interp1d
W=Path(__file__).resolve().parents[1]/'work/round2-050'
O=W.parent
from kinematics import fk
geom=np.array(json.loads((W/'path.hpp').read_text().splitlines()[2].split('=')[1][:-1].replace('{','[').replace('}',']')))
D=W/'session-VQoGJBzw'
B=W.parent/'egm-sequence/session-b3C3Bu0Y'
def read(path):
 with path.open() as f:return list(csv.DictReader(f))
def wire(path):
 with (path/'frames.csv').open() as f:raw=list(csv.reader(f))[1:]
 t0=int(raw[0][0])
 for i,a in enumerate('LR'):
  r,x=[[row for row in raw if row[1]==a+'_'+k] for k in ('rx','tx')]
  assert all(int(row[3])==j and row[8]=='1' for run in (r,x) for j,row in enumerate(run))
  def parse(run):
   q=np.array([row[9:16] for row in run],float)
   return (np.array([int(row[0]) for row in run])-t0)*1e-9,q,fk(q,i,geom)
  yield a,t0,parse(r),parse(x),x
def delay(t,y,u,p):
 ref=interp1d(u,p,axis=0,assume_sorted=True)
 def rms(d):
  return np.sqrt(np.mean(np.sum((y-ref(t-d*.001))**2,axis=1)))
 fit=minimize_scalar(rms,bounds=(-100,350),method='bounded',options={'xatol':.01})
 return np.array([fit.x,rms(0),fit.fun,rms(200)])
def cross(t,z,level):
 idx=np.where(z>=level)[0][0]
 assert idx>0
 return np.interp(level,z[idx-1:idx+1],t[idx-1:idx+1])
records=[]; plots={}
def measure(name,arm,tag,t,q,y,u,b,p,l,h):
 k=(t>=l)&(t<=h)
 m=delay(t[k],y[k],u,p)
 n=delay(t[k],q[k],u,b)
 print(name,arm,tag,'xyz',m.round(4),'joints',n.round(4))
 records.append([name,arm,tag,*m,*n])
log=(B/'boot_run3/launch.log').read_text().splitlines()
for a,t0,(t,q,y),(u,b,p),x in wire(B):
 def stamp(key):return [(float(re.search(r'\[(\d+\.\d+)\]',r)[1])-t0/1e9) for r in log if key in r]
 start=stamp('Accepted new action goal');end=stamp('Goal reached, success!')
 for l,h,tag in zip(start,end,['AB','BC','CA']):measure('pos',a,tag,t,q,y,u,b,p,l,h)
 measure('pos',a,'all',t,q,y,u,b,p,start[0],end[-1])
 if a=='R':
  d=p[np.searchsorted(u,end[0])]-p[np.searchsorted(u,start[0])]
  d=d/np.linalg.norm(d)
  plots['pos']=(u-start[0],(p-p[np.searchsorted(u,start[0])])@d,t-start[0],(y-p[np.searchsorted(u,start[0])])@d)
trace=read(D/'trace.csv'); control=np.array([float(r['monotonic_s']) for r in trace])
origin=float(re.search(r'STREAM (\d+)',(D/'probe.log').read_text())[1])*1e-9
stream=control-origin
new=json.loads((D/'metrics.json').read_text())
S,T=new['received_s'];back=T+4.2;corner=back+3;sw=corner+T-S;last=sw+S-8;finish=last+3+.85
for a,t0,(t,q,y),(u,b,p),x in wire(D):
 idx=np.array([int(r[a+'_seq']) for r in trace])
 assert np.max(abs(q[idx]-np.array([[float(r[f'{a}_J{k}']) for k in range(1,8)] for r in trace])))<1e-7
 offset=np.median(t[idx]-stream)
 # Time origin for grouping data only. All differences in delay() use capture time.
 t-=offset;u-=offset
 F=np.array([k for k,r in enumerate(x) if r[16]])
 assert np.all(F==np.arange(F[0],F[-1]+1))
 print(a,'period ms',np.quantile(np.diff(t[F])*1e3,[0,.5,.95,.99,1]),'reply ms',np.quantile((u[F]-t[F])*1e3,[0,.5,.95,.99,1]),'mean',np.mean(np.diff(t[F]))*1000)
 v=np.array([[float(e or 0) for e in r[16:]] for r in x])
 start=0 if a=='L' else 4
 for l,h,tag in [(start,start+3.98,'X+'),(8,T,'Y+'),(T,T+4.1,'Z+'),(back,corner,'Z-'),(corner,last,'Y-'),(last,finish+.2,'X-'),(0,finish+.2,'all')]:
  measure('ff',a,tag,t,q,y,u,b,p,l,h)
 x0=p[F[0],0];sel=(u>start-.1)&(u<start+4);selr=(t>start-.1)&(t<start+4)
 tx0=u[np.nonzero(abs(v).max(axis=1)>1e-7)[0][0]]
 print('tx0',tx0,'X level mm / tx from first / rx from first / lag')
 for z in [.01,.05,.1,.5,1,4,8,12,16,20,23]:
  h=cross(u[sel],p[sel,0]-x0,z);k=cross(t[selr],y[selr,0]-x0,z)
  print(z,*(np.array([h-tx0,k-tx0,k-h])*1000).round(2))
 plots['start'+a]=(u-tx0,p[:,0]-x0,t-tx0,y[:,0]-x0)
 if a=='R':plots['ff']=(u-start,p[:,0]-x0,t-start,y[:,0]-x0)
 # Compare raw onset thresholds and avoid a first sample noise trigger
 before=(t>=tx0-.4)&(t<tx0);originq=np.median(q[before],axis=0)
 for threshold in [.001,.003,.01]:
  change=np.max(abs(q-originq),axis=1)
  hit=np.where((t>=tx0)&(np.convolve((change>=threshold).astype(int),np.ones(3),mode='full')[2:]==3))[0][0]
  print('joint',a,threshold,round((t[hit]-tx0)*1000,1),np.argmax(abs(q[hit]-originq))+1,'idle floor',change[before].max())
 for tag,event in [('speed',S),('turn',T)]:
  req=read(D/'updates.csv')[int(tag=='turn')]
  et=control-int(req['sent_ns'])*1e-9
  # project 3D velocities onto the change from the old to new velocity
  old,newvec=([0,6,0],[0,10,0]) if a=='L' else ([0,-9,0],[0,-6,0])
  if tag=='turn':old,newvec=newvec,[0,0,8 if a=='L' else 7]
  diff=np.subtract(newvec,old)
  xyz=np.array([[float(r[a+'_'+k]) for k in 'xyz'] for r in trace])
  def progress(z):return ((z-np.array(old))@diff)/(diff@diff)
  vel=np.array([[float(r[a+'_v'+k]) for k in 'xyz'] for r in trace])
  grid=np.arange(-.35,1.25,.001)
  vnom=np.interp(grid,et,progress(vel))
  measures=[]
  if tag=="speed":continue  # Feedback ripple masks small early speed changes.
  for width in [.04,.08,.12]:
   xh=np.array([np.interp(grid+width,et,col) for col in xyz.T]).T
   xl=np.array([np.interp(grid-width,et,col) for col in xyz.T]).T
   pr=progress((xh-xl)/(2*width))
   if width==.08: plots[a+tag]=(grid,vnom,pr)
   measures.append([1000*cross(grid[grid>=0],pr[grid>=0],z) for z in [.1,.5,.9]])
  print(a,tag,'mid',np.round(measures,1),'nominal',np.round([1000*cross(grid,vnom,z) for z in [.1,.5,.9]],2))
np.savetxt(O/'Round2-lag.csv',np.array(records,dtype=object),fmt=['%s']*3+['%.6f']*8,delimiter=',',header='mode,arm,leg,xyz_fit_ms,xyz_raw_rms_mm,xyz_fit_rms_mm,xyz_200ms_rms_mm,joint_fit_ms,joint_raw_rms_deg,joint_fit_rms_deg,joint_200ms_rms_deg',comments='')
N=W.parent/'next/session-EMorKiOx'
r=read(N/'trace.csv')
tr=np.array([float(z['monotonic_s']) for z in r])
for ev in read(N/'events.csv'):
 e=int(ev['sent_ns'])*1e-9;speed=int(ev['phase'][5:])
 print('stop',speed)
 for a in 'LR':
  position=np.array([float(z[a+'_s']) for z in r])
  def travel(times):return np.interp(times,tr-e,position)-np.interp(0,tr-e,position)
  print(a,'at 100/200 ms',travel([.1,.2]),'ideal decel time',speed/35)
  if speed==30:plots['stop'+a]=(tr-e,travel(tr-e))
  times=np.arange(-.15,1.2,.001)
  for dt in [.02,.04,.08]:
   speedratio=(travel(times+dt)-travel(times-dt))/(2*dt*speed)
   ix=times>=0
   print(dt,'half',cross(times[ix],1-speedratio[ix],.5))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.size':10,'text.color':'#153447','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':'#d4dfe3','ytick.color':'#4b6577','xtick.color':'#4b6577','axes.unicode_minus':False})
fig,axs=plt.subplots(2,2,figsize=(12,7.5))
fig.subplots_adjust(left=.078,right=.963,bottom=.105,top=.80,hspace=.68,wspace=.23)
fig.text(.044,.92,'YuMi  实测时延  /  跟随、起步和制动',fontproperties=font,fontsize=19)
fig.text(.045,.861,'上排为右臂运动中段的局部放大，标题为该臂全程拟合结果。下排从首次非零速度包或停止事件起算。',fontproperties=font,fontsize=11)
for ax in axs.flat:
 ax.grid(axis='y',color='#e1e8eb');ax.tick_params(length=0,pad=6)
 ax.set_ylabel('mm',rotation=0,va='center',labelpad=16)
def title(ax,s,x):
 ax.set_title(s,fontproperties=font,fontsize=12,loc='left',pad=12)
 ax.set_xlabel(x,fontproperties=font,labelpad=6)
def legend(ax):ax.legend(prop=font,ncol=1,loc='upper left',frameon=False,handlelength=2)
color=['#08697b','#cc5922']
for ax,key in zip(axs[0],['pos','ff']):
 u,p,t,y=plots[key]
 i=(u>=1.4)&(u<=2.6);k=(t>=1.4)&(t<=2.6)
 print(key,'plot',p[i].min(),p[i].max())
 ax.plot(u[i],p[i],color='#797d93',lw=2.4,ls='--',label='下发位置')
 ax.plot(t[k],y[k],color=color[0],lw=1.7,label='关节反馈换算')
 ax.set_xlim(1.45,2.55)
 title(ax,'旧版纯位置  ·  整体滞后 208 ms' if key=='pos' else '本轮位置与速度前馈  ·  整体滞后 10 ms','首段路径投影，时间 (s)' if key=='pos' else 'X 方向位移，时间 (s)')
 legend(ax)
ax=axs[1,0]
for a,col in zip('LR',color):
 u,p,t,y=plots['start'+a]
 if a=='L':ax.plot(u*1e3,p,ls='--',color='#797d93',lw=1.5,label='左臂位置指令')
 ax.plot(t*1e3,y,color=col,lw=1.7,label=('左' if a=='L' else '右')+'臂反馈')
 ax.scatter([cross(t[(t>-.01)&(t<1)],y[(t>-.01)&(t<1)],.1)*1e3],[.1],color=col,s=26,zorder=4)
ax.axhline(.1,ls=':',color='#8d8d8d',lw=1)
ax.set_xlim(0,320);ax.set_ylim(-.02,.48)
title(ax,'第二轮起步  ·  反馈达到 0.1 mm 用了 194–243 ms','从各臂首次非零速度包起 (ms)');legend(ax)
ax=axs[1,1]
for a,col in zip('LR',color):
 t,z=plots['stop'+a];sel=(t>=-.01)&(t<=1.1)
 ax.plot(t[sel]*1e3,z[sel],lw=2 if a=='L' else 1.5,color=col,label=('左' if a=='L' else '右')+'臂反馈')
g=np.linspace(0,1.1,500);h=np.minimum(g,30/35)
ax.plot(g*1e3,30*h-17.5*h*h,'--',lw=1.6,color='#797d93',label='理想线性减速')
ax.set_xlim(0,1050);ax.set_ylim(-.2,15)
title(ax,'第一轮 30 mm/s 事件停止  ·  续行约 13.6 mm','从软件发出停止事件起 (ms)');legend(ax)
fig.savefig(O/'Latency.png',dpi=125)
