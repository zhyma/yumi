"""Metrics for one complete supervised run. All triggering times on CLOCK_MONOTONIC."""
import csv,json,sys,math,statistics as st
from pathlib import Path
D=Path(sys.argv[1])
def load(name):
    with (D/name).open() as f:return list(csv.DictReader(f))
def require(ok,msg):
    if not ok:raise ValueError(msg)
require('PASS_RELEASED' in (D/'probe.log').read_text(),'incomplete run')
rows=[{k:v if k=='phase' else float(v) for k,v in r.items()} for r in load('trace.csv')]
times=[r['monotonic_s'] for r in rows]
require(all(math.isfinite(x) for row in rows for key,x in row.items() if key!='phase'),'invalid number')
require(all(0<b-a<.031 for a,b in zip(times,times[1:])),'clock gap')
events={r['phase']:int(r['sent_ns'])/1e9 for r in load('events.csv')}
require(list(events)==['event5','event15','event30'],'event order')
goals={'target50':50.,'target100':100.,'return0':0.}
def group(k):
    g=[r for r in rows if r['phase']==k]
    require(len(g)>30,'missing '+k)
    return g
def ptp(g,a):
    keys=[a+'_J'+str(i) for i in range(1,8)]
    return max(max(r[k] for r in g)-min(r[k] for r in g) for k in keys)
def ts(r):return r['monotonic_s']
report=dict(source='field' if (D/'egm.pcap').exists() else 'simulation',duration_s=times[-1]-times[0],
            max_skew_mm=max(abs(r['L_s']-r['R_s']) for r in rows),
            max_joint_error_deg=max(r['joint_error_deg'] for r in rows),arms=[])
for name in ('event5','event15','target50','event30','target100','return0'):
    move=group(name); brake=group('brake_'+name)
    fixed=group('fixed_'+name); echo=group('echo_'+name)
    for a in 'LR':
        key=a+'_s'
        entry=dict(phase=name,arm=a,stop_s_mm=st.median(r[key] for r in echo[-20:]),
                   fixed_ptp_deg=ptp(fixed,a),echo_ptp_deg=ptp(echo,a),
                   total_ptp_deg=ptp(fixed+echo,a),cross_track_mm=max(r[a+'_off'] for r in move+brake))
        if name in events:
            sent=events[name]; speed=float(name[5:])
            before=max((r for r in move if ts(r)<=sent),key=ts)
            after=next(r for r in move+brake if ts(r)>sent)
            at=before[key]+(after[key]-before[key])*(sent-ts(before))/(ts(after)-ts(before))
            vmax=max(brake+fixed+echo,key=lambda r:r[key])
            zero=next(r for r in brake if r['request_mm_s']==0)
            cruise=[(r[key]-move[i-20][key])/(ts(r)-ts(move[i-20]))
                    for i,r in enumerate(move) if i>=20 and move[i-20]['request_mm_s']==speed]
            require(len(cruise)>10 and brake[0]['request_mm_s']<speed,'missing cruise or brake')
            entry.update(cruise_mm_s=st.median(cruise),event_s_mm=at,
                event_to_first_lower_request_ms=1000*(ts(brake[0])-sent),
                event_to_request_zero_ms=1000*(ts(zero)-sent),
                event_to_peak_ms=1000*(ts(vmax)-sent),extra_mm=vmax[key]-at)
        else:
            goal=goals[name]
            xyz=[st.median(r[a+'_'+k] for r in echo[-20:]) for k in ('dx','dy','dz')]
            entry.update(goal_mm=goal,error_mm=math.dist(xyz,[0.,(.8 if a=='L' else -.8)*goal,.6*goal]))
        report['arms'].append(entry)
(D/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
print('Metrics saved',D/'metrics.json')
