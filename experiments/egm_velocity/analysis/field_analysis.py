"""Read-only analysis of the completed Round 2 run."""
import numpy as np, csv, json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
base=Path(__file__).resolve().parents[1]/'work/round2-050'
s=base/'session-VQoGJBzw'
out=base.parent
metrics=json.loads((s/'metrics.json').read_text())
assert metrics['source']=='field' and all(m['speed_check'] for m in metrics['arms'].values())
with (s/'trace.csv').open() as f:rows=list(csv.DictReader(f))
def c(k):return np.array([float(r[k]) for r in rows])
t=c('monotonic_s')-c('monotonic_s')[0]
with (s/'frames.csv').open() as f: frames=list(csv.reader(f))[1:]
msg={}
for key in ('L_rx','L_tx','R_rx','R_tx'):
 r=[v for v in frames if v[1]==key]
 assert all(i==int(v[3]) and v[8]=='1' for i,v in enumerate(r))
 msg[key]=r
checks={}
for a in 'LR':
 rx=msg[a+'_rx'];tx=msg[a+'_tx']
 assert all(int(x[0])>=int(y[0]) for x,y in zip(tx,rx))
 g=[r for r in rows if r['phase']==('right' if a=='L' else 'left')]
 i=int(g[0][a+'_seq']);j=int(g[-1][a+'_seq'])
 span=tx[i:j+1]
 q_ref=np.array([r[9:16] for r in span],float);velocity=np.array([r[16:23] for r in span],float)
 assert np.ptp(q_ref,axis=0).max()==0 and abs(velocity).max()==0
 measured=np.array([r[9:16] for r in rx],float)
 positions=np.array([[r[a+'_'+k] for k in 'xyz'] for r in g],float)
 dt=np.array([float(r['monotonic_s']) for r in g])
 drift=np.linalg.norm(positions-positions[0],axis=1)
 assert abs(drift.max()-metrics['arms'][a]['stationary_drift_mm'])<1e-8
 maxspan=max(np.linalg.norm(positions-p,axis=1).max() for p in positions)
 vel_rows=[v for v in tx if v[16]]
 start=int(vel_rows[0][3]);end=int(vel_rows[-1][3])
 assert len(vel_rows)==end-start+1
 assert all(x[5:8]==['1','3','2'] for x in rx[start:end+1])
 stop=next(x for x in rx[end+1:] if x[5:8]!=['1','3','2'])
 win=np.ptp(measured[i:j+1],axis=0)
 checks[a]=dict(hold_seq=[i,j],held_packets=len(span),fixed_reference=True,zero_velocity=True,hold_range_deg=win.tolist(),hold_max_3d_span_mm=maxspan,hold_peak_from_entry_mm=drift.max(),hold_peak_s=(dt[drift.argmax()]-dt[0]),activation_span_deg=np.ptp(measured[:start],axis=0).tolist(),velocity_packets=len(vel_rows),command_peak_deg_s=abs(np.array([x[16:23] for x in vel_rows],float)).max(),release_to_state_change_s=(int(stop[0])-int(tx[end+1][0]))*1e-9)
 if a=='L':
  left_time=dt-dt[0];left_drift=drift
  lt=(np.array([int(x[0]) for x in rx[i:j+1]])-int(rx[i][0]))*1e-9
  j3=measured[i:j+1,2]-measured[i,2]
print(json.dumps(checks,indent=2))
(base/'field-checks.json').write_text(json.dumps(checks,indent=2)+'\n')
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
plt.rcParams.update({'font.size':10,'text.color':'#153447','axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':'#d4dfe3','ytick.color':'#4b6577','xtick.color':'#4b6577','axes.unicode_minus':False})
fig=plt.figure(figsize=(12,8))
gs=fig.add_gridspec(5,2,height_ratios=[1,1,1,.27,1.3],left=.09,right=.962,bottom=.08,top=.84,hspace=.42,wspace=.21)
fig.text(.05,.935,'第二轮实机  /  双臂三轴往返',fontproperties=font,fontsize=20)
fig.text(.05,.887,'夹爪基座位移由关节反馈估算     ·     时间从授权后首个控制样本起算',fontproperties=font,fontsize=11)
start=int(next(i for i,r in enumerate(rows) if r['phase']=='left'))
ts,tt=np.array(metrics['received_s'])+t[start]-float(rows[start]['t'])
def style(ax):
 ax.grid(axis='y',color='#e4eaee');ax.axhline(0,color='#a4b6c2',lw=.7);ax.tick_params(length=0,pad=5)
for index,k in enumerate('xyz'):
 ax=fig.add_subplot(gs[index,:]);style(ax)
 ax.set_xlim(0,32);ax.set_xticks(np.arange(0,33,2))
 if index!=2:ax.set_xticklabels([])
 for a,color,ls,label in [('L','#05687b','-','左臂'),('R','#d26526','--','右臂')]:
  ax.plot(t,c(a+'_'+k),ls,lw=2,color=color,label=label)
 for event in (ts,tt):ax.axvline(event,color='#694fa9',ls=':',lw=1.4)
 ax.axvspan(t[start]+4,t[start]+8,color='#048298',alpha=.075)
 ax.set_ylabel(k.upper()+'\nmm',rotation=0,va='center',labelpad=22)
 if index==0:
  ax.set_ylim(-2,32);ax.legend(prop=font,frameon=False,loc='upper right',bbox_to_anchor=(1,1.83),ncol=2)
  ax.text(ts-.15,27,'换速',color='#694fa9',ha='right',fontproperties=font)
  ax.text(tt+.15,27,'转向',color='#694fa9',fontproperties=font)
  ax.text(t[start]+6,10,'左臂保持',color='#05687b',ha='center',fontproperties=font)
 if index==2:ax.text(1.016,-.19,'s',transform=ax.transAxes)
for i,(time,y,title) in enumerate([(left_time,left_drift,'左臂保持时，距保持起点的三维位移  (mm)'),(lt,j3,'同一时段，左 J3 相对保持起点的变化  (°)')]):
 ax=fig.add_subplot(gs[4,i]);style(ax);ax.set_xlim(0,4)
 ax.plot(time,y,color='#05687b',lw=1.4)
 ax.set_title(title,loc='left',fontproperties=font,pad=12)
 ax.set_xlabel('保持时间 (s)',fontproperties=font);ax.set_xticks(range(5))
 if i==0:
  idx=y.argmax(); ax.scatter(time[idx],y[idx],s=28,c='#c75419',zorder=3)
  ax.set_ylim(-.01,.26);ax.text(time[idx]+.09,y[idx]+.012,'0.209 mm',color='#bd581e')
fig.savefig(out/'Round2-field.png',dpi=140)
