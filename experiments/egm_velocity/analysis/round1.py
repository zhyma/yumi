from pathlib import Path
import numpy as np
import csv,json
from scipy.spatial.transform import Rotation
base=Path(__file__).resolve().parents[1]
W=base/'work/next'
D=W/'session-EMorKiOx'
out=base/'work'
raw=list(csv.reader((D/'frames.csv').open()))[1:]
trace=list(csv.DictReader((D/'trace.csv').open()))
events=list(csv.DictReader((D/'events.csv').open()))
log=(D/'probe.log').read_text()
assert 'BLOCKED' in log and 'SETTLED target50' in log and 'SETTLED event30' not in log
assert not any(x['seq_discontinuities'] or x['bad'] for x in json.loads((D/'summary.json').read_text()).values())
geom=np.array(json.loads((W/'path.hpp').read_text().splitlines()[2].split('=')[1][:-1].replace('{','[').replace('}',']')))
def fk(q,a):
    R=np.tile(np.eye(3),(len(q),1,1))
    p=np.zeros((len(q),3))
    for k,j in enumerate([0,1,6,2,3,4,5,-1]):
        g=geom[a,k]
        p+=R@g[:3]
        R=R@g[3:].reshape(3,3)
        if j>=0:R=R@Rotation.from_euler('z',q[:,j],degrees=True).as_matrix()
    return p*1000
def field(k):return np.array([float(r[k]) for r in trace])
phase=np.array([r['phase'] for r in trace])
t=field('monotonic_s')
req=field('request_mm_s')
angles=[];pos=[];table=[];responses=[];post=[]
for ai,a in enumerate('LR'):
    batches=[[r for r in raw if r[1]==a+'_'+s] for s in ('rx','tx')]
    for b in batches:assert all(int(r[3])==i for i,r in enumerate(b))
    rx,tx=batches
    q=np.array([r[9:16] for r in rx],float)
    ref=np.array([r[9:16] for r in tx],float)
    v=np.array([[float(e or 0) for e in r[16:]] for r in tx])
    idx=field(a+'_seq').astype(int)
    stamp=np.array([int(r[0]) for r in rx])
    send=np.array([int(r[0]) for r in tx])
    xyz=fk(q,ai)
    xyz-=xyz[idx[0]].copy()
    vec=np.array([0,.8*(-1)**ai,.6])
    path=xyz@vec
    assert np.max(abs(field(a+'_s')-path[idx]))<.00001
    angles.append(q);pos.append(xyz)
    print(a,'max speed',np.abs(v).max(),'peak across trace',np.max(path[idx]),'last 15 median XYZ',np.median(xyz[-15:],axis=0))
    for event in events:
        name=event['phase']; e=int(event['sent_ns'])/1e9
        move=np.where(phase==name)[0]
        speed=float(name[5:])
        stop=np.where(phase=='brake_'+name)[0]
        i=stop[0]; k=idx[i]
        at=np.interp(e,t,path[idx])
        sat=move[req[move]==speed]
        cruise=np.median((path[idx[sat[20:]]]-path[idx[sat[:-20]]])/(t[sat[20:]]-t[sat[:-20]]))
        z=k+np.flatnonzero(np.max(abs(v[k:]),axis=1)==0)[0]
        zi=stop[req[stop]==0][0]
        peak=stop[np.argmax(path[idx[stop]])]
        print(name,'first',k,'zero',z,'last sample before brake',path[idx[i-1]],'first brake pos',path[k])
        table.append([a,int(speed),cruise,1000*(t[i]-e),1000*(t[zi]-e),at,path[idx[peak]],path[idx[peak]]-at,1000*(t[peak]-e),(send[z]-send[k+1])*1e-6])
    f=idx[np.where(phase=='fixed_event30')[0][0]]
    hit=14361
    print('first,hit traces',f,idx[-1],np.ptp(q[f:hit+1],axis=0),np.ptp(q[f-1:hit+1],axis=0))
    assert np.ptp(ref[z:],axis=0).max()==0 and np.max(abs(v[z:]))==0
    for stage in ['event5','event15','target50','event30']:
        for mode in ['fixed','echo']:
            ix=idx[phase==mode+'_'+stage]
            if len(ix)==0:continue
            if stage=='event30':
                assert (np.ptp(angles[0][14335:hit],axis=0)<.03).all()
                assert (np.ptp(angles[0][14335:hit+1],axis=0)[:2]>=.03).all()
                ix=np.arange(f,hit+1)
            u=slice(ix[0] if stage=='event30' else ix[0]+1,ix[-1]+1)
            median=np.median(xyz[ix[-20:]],axis=0)
            e50=np.linalg.norm(median-vec*50) if stage=='target50' else None
            Wq=np.ptp(q[u],axis=0)
            responses.append([a,stage,('fixed_interrupted' if stage=='event30' else mode),(stamp[ix[-1]]-stamp[ix[0]])*1e-9,Wq.argmax()+1,Wq.max(),*np.ptp(xyz[u],axis=0),np.ptp(ref[u],axis=0).max(),np.linalg.norm(q[u]-ref[u],np.inf,axis=1).max(),e50])
            if stage=='target50':print('target50',mode,median,e50)
    for k in [hit,len(tx)-248*2]:
        print('post',a,round((stamp[len(tx)-1]-stamp[k])*1e-9,4),np.ptp(q[k:len(tx)],axis=0),np.ptp(xyz[k:len(tx)],axis=0))
    post.append([(stamp[hit:len(tx)]-stamp[hit])*1e-9,xyz[hit:len(tx)],q[hit:len(tx)]-ref[hit:]])
def save(key,head,data):
    with (out/('Round1-'+key+'.csv')).open('w') as f:
        w=csv.writer(f);w.writerow(head.split())
        for row in data:
            line=[round(x,6) if isinstance(x,float) else x for x in row]
            print(line);w.writerow(line)
save('events','arm speed_setting_mm_s measured_cruise_mm_s first_lower_request_ms request_zero_ms at_event_mm peak_mm extra_mm peak_ms wire_ramp_ms',table)
save('hold','arm phase strategy observed_s peak_joint swing_deg X_ptp_mm Y_ptp_mm Z_ptp_mm tx_ptp_deg worst_rx_tx_diff_deg target50_error_mm',responses)
print('peak skew',np.max(abs(field('L_s')-field('R_s'))))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
navy='#184970';sea='#008573';rust='#c24721'
plt.rcParams.update({'font.family':'Noto Sans CJK JP','axes.unicode_minus':False,'text.color':'#183449','axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#c4d2dc','xtick.color':'#40586a','ytick.color':'#40586a','font.size':10})
fig=plt.figure(figsize=(11.6,8.2),facecolor='#f5f8fa')
gs=fig.add_gridspec(3,3,left=.082,right=.966,top=.835,bottom=.106,hspace=.78,wspace=.32)
fig.text(.055,.935,'第一轮实机  /  三档事件制动与停稳检查',fontsize=19,weight='bold')
fig.text(.055,.887,'双臂均完成 50 mm 定位。30 mm/s 档制动后左臂 J1、J2 同帧超限，未执行 100 mm 定位和回程。',color='#41566c',fontsize=11)
fig.text(.96,.934,'停稳保护触发',color=rust,ha='right',weight='bold',fontsize=13)
ax=fig.add_subplot(gs[0,:])
ax.set_title('每手沿斜线的位移（mm，双臂平均）',loc='left',fontsize=12,weight='bold',pad=10)
avg=.5*(field("L_s")+field("R_s"))
ax.plot(t-t[0],avg,c=navy,lw=2)
ax.set(xlim=(0,20),ylim=(-3,113),xticks=range(0,21,2),yticks=[0,25,50,75,100],xlabel='记录时间（s）')
ax.axhline(100,ls='--',color='#8399a6',lw=.9)
ax.text(.25,103,'未到达的目标 100 mm',fontsize=9,color='#526777')
ax.text(15.4,56,'50 mm 定位',ha='center',color=sea)
for j,ev in enumerate(events):
    es=int(ev['sent_ns'])/1e9
    name=ev['phase']
    val=np.interp(es,t,avg)
    ax.scatter(es-t[0],val,c=rust,zorder=6,s=29)
    ax.text(es-t[0]-.3,val+7,name[5:]+' mm/s',ha='right',color=rust)
    sub=fig.add_subplot(gs[1,j])
    end=t[np.where(phase=='fixed_'+name)[0][0]]
    mask=(t>es)&(t<end)
    sub.set_title(name[5:]+' mm/s  ·  续行距离（mm）',loc='left',fontsize=11,weight='bold')
    for ai,a in enumerate('LR'):
        progress=field(a+'_s')
        delta=progress[mask]-np.interp(es,t,progress)
        sub.plot(np.r_[0,t[mask]-es],np.r_[0,delta],color=[navy,sea][ai],ls=['-','--'][ai],lw=1.65,label=('左臂' if not ai else '右臂')+f' {max(delta):.2f}')
    sub.set(xlim=(0,1.05),xlabel='触发后时间（s）')
    sub.legend(loc='lower right',fontsize=9,edgecolor='none')
last=fig.add_subplot(gs[2,:])
last.set_title('锁定后至实体 Stop 前  /  夹爪基座 Y 向位移相对各自中位数的变化（mm）',loc='left',fontsize=11.5,weight='bold',pad=10)
for ai,(ts,p,_) in enumerate(post):
    last.plot(ts,p[:,1]-np.median(p[:,1]),lw=1.45,color=[navy,sea][ai],label=('左臂' if not ai else '右臂')+f' 峰峰值 {np.ptp(p[:,1]):.3f} mm')
last.legend(ncol=2,loc='upper right',edgecolor='none',fontsize=9)
last.set(xlim=(0,14.16),ylim=(-.22,.27),xticks=range(0,15),xlabel='锁定后时间（s）')
for ax in fig.axes:ax.grid(axis='y',color='#dce6ea',lw=.75);ax.set_axisbelow(True)
fig.text(.082,.027,'位移由反馈关节角和机器人模型估算。续行距离从软件事件发出时算到首个制动阶段内的最远点，每档一次。',fontsize=10,color='#445d6e')
fig.savefig(out/'Round1.png',dpi=120)
