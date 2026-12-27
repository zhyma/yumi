"""Audit the T5/T6/T7 trace. Displacements are gripper-base FK in millimetres."""
import csv,json,math,re,statistics as st
from pathlib import Path

def check(ok,why):
    if not ok:raise ValueError(why)
def analyze(d):
    log=(d/'probe.log').read_text()
    check('PASS_RELEASED' in log and 'BLOCKED' not in log and log.count('SETTLED ')==2,'incomplete')
    ack=re.findall(r'^ACCEPT ([ST]) ([0-9.]+)$',log,re.M)
    check([x for x,_ in ack]==['S','T'],'update sequence')
    speed,turn=[float(t) for _,t in ack]
    check(10.17<=speed<=10.33 and 11.67<=turn<=11.83,'update windows')
    with (d/'updates.csv').open() as f:events=list(csv.DictReader(f))
    check([r['command'] for r in events]==['S','T'],'missing sends')
    start=int(re.search(r'^STREAM (\d+)$',log,re.M)[1])
    with (d/'trace.csv').open() as f:
        rows=[{k:v if k=='phase' else float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    check(all(math.isfinite(v) for r in rows for k,v in r.items() if k!='phase'),'nonfinite')
    check(all(0<y['monotonic_s']-x['monotonic_s']<.031 for x,y in zip(rows,rows[1:])),'timestamp')
    check([x['phase'] for i,x in enumerate(rows) if not i or rows[i-1]['phase']!=x['phase']]==
          ['zero','left','right','out','speed','turn','return','brake','fixed','echo'],'phases')
    report=dict(source='field' if (d/'egm.pcap').exists() else 'simulation',
                elapsed_s=rows[-1]['monotonic_s']-rows[0]['monotonic_s'],
                received_s=[speed,turn],send_to_accept_ms=[(v-(int(e['sent_ns'])-start)/1e9)*1000
                for v,e in zip([speed,turn],events)],arms={})
    motion=[x for x in rows if x['phase'] not in ('zero','brake','fixed','echo')]
    for a in 'LR':
        def pos(r):return [r[a+'_'+k] for k in 'xyz']
        def vel(k,b,e):
            g=[r for r in motion if b<=r['t']<=e]
            check(len(g)>20,'short speed plateau')
            return st.median((y[a+'_'+k]-x[a+'_'+k])/(y['t']-x['t']) for x,y in zip(g,g[16:]))
        def ptp(k):
            g=[r for r in rows if r['phase']==k]
            return [max(r[a+'_J'+str(i)] for r in g)-min(r[a+'_J'+str(i)] for r in g) for i in range(1,8)]
        left=a=='L'
        inactive=[pos(r) for r in motion if r['phase']==('right' if left else 'left')]
        drift=max(math.dist(x,inactive[0]) for x in inactive)
        v=[vel('x',1.2 if left else 5.2,2.8 if left else 6.8),
           vel('y',9.05,10.05),vel('y',speed+1.,turn-.04),vel('z',turn+1.2,turn+2.8),
           vel('z',turn+5.4,turn+6.8),vel('y',turn+7.2+turn-speed+1.1,turn+7.2+turn-8.-.2),
           vel('x',2*turn+.4,2*turn+1.9)]
        expected=[8.,6.,10.,8.,-8.,-6.,-8.] if left else [8.,-9.,-6.,7.,-7.,9.,-8.]
        final=math.dist(pos(rows[-1]),[0]*3)
        report['arms'][a]=dict(stationary_drift_mm=drift,plateaus_mm_s=v,
            excursion_mm=[max(abs(pos(r)[i]) for r in motion) for i in range(3)],
            peak_error_mm=max(r[a+'_error'] for r in motion),fixed_ptp_deg=ptp('fixed'),
            echo_ptp_deg=ptp('echo'),return_error_mm=final,
            speed_check=all(abs(x-y)<abs(y)*.1 for x,y in zip(v,expected)))
    (d/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report
if __name__=='__main__':
    import sys
    print(json.dumps(analyze(Path(sys.argv[1])),indent=2))
