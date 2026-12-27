"""Draw the simulated sequence using the nominal run's actual event times."""
from pathlib import Path
import sys,csv,json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
D=Path(__file__).resolve().parent
run=Path(sys.argv[1])
assert json.loads((run/'metrics.json').read_text())['source']=='simulation'
with (run/'trace.csv').open() as f:rows=list(csv.DictReader(f))
with (run/'events.csv').open() as f:events=list(csv.DictReader(f))
def field(k):return np.array([float(r[k]) for r in rows])
clock=field('monotonic_s'); t=clock-clock[0]
v=field('request_mm_s')
s=(field('L_s')+field('R_s'))/2
ph=np.array([r['phase'] for r in rows])
navy='#143b5b';rust='#be4c22';te='#007f70'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'text.color':navy,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#c4d2dc','xtick.color':'#40586a','ytick.color':'#40586a','font.size':10})
fig,(a,b)=plt.subplots(2,1,figsize=(11,6.1),sharex=True,facecolor='#f4f7fa')
fig.subplots_adjust(left=.08,right=.963,bottom=.16,top=.79,hspace=.34)
fig.text(.053,.916,'第一轮  /  一次双臂往返，三次随机触发减速',weight='bold',fontsize=18)
fig.text(.955,.918,'离线仿真',ha='right',color=rust,fontsize=14,weight='bold')
fig.text(.054,.858,'折线表示单程斜向的路径投影。蓝色阴影为停稳观察时段。橙色虚线为监督程序发出停止事件的时刻。',color='#425a73',fontsize=10)
a.plot(t,s,color=navy,lw=2)
b.plot(t,v,color=te,lw=2)
for ax,title in [(a,'每手位移（mm，两臂均值）'),(b,'路径速度指令（mm/s，正向外，负向回程）')]:
    ax.set_xlim(0,t[-1]+.4)
    ax.set_title(title,loc='left',fontsize=11,pad=7,weight='bold')
    ax.grid(axis='y',color='#e0e6ed')
    ax.set_axisbelow(True)
    for name in ('event5','event15','target50','event30','target100','return0'):
        ax.axvspan(t[ph=='fixed_'+name][0],t[ph=='echo_'+name][-1],color='#dfecf6',alpha=.75,zorder=0)
for ev in events:
    pos=int(ev['sent_ns'])/1e9-clock[0]
    for ax in [a,b]:ax.axvline(pos,c=rust,lw=1.2,ls='--')
    speed=int(ev['phase'][5:])
    b.scatter(pos,speed,color=rust,zorder=5,s=27)
    b.text(pos-.23,speed+3.2,str(speed)+' mm/s',ha='right',color=rust)
for name,lbl in [('target50','50 mm'),('target100','100 mm'),('return0','回起点附近')]:
    idx=np.flatnonzero(ph=='echo_'+name)[0]
    a.text(t[idx],s[idx]+8,lbl,ha='center',weight='bold')
a.set(ylim=(-5,125),yticks=[0,25,50,75,100])
b.set(ylim=(-20,42),yticks=[-15,0,15,30],xticks=range(0,37,3),xlabel='运动程序运行时间（秒）')
fig.text(.053,.035,'本例只演示程序时序。实机触发时刻会变化，若联锁触发，后续动作取消。',fontsize=10,color='#425a73')
fig.savefig(D/'preview.png',dpi=130)
