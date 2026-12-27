"""Read only the completed control trace. Never treat a partial test as a pass."""
import csv,json,math,sys
from pathlib import Path

def require(ok,why):
    if not ok:raise ValueError(why)

def analyze(d):
    log=(d/'probe.log').read_text()
    phases=['zero','target100','compare30','return0']
    require('PASS_RELEASED' in log and 'BLOCKED' not in log and
            [x for x in log.splitlines() if x.startswith('SETTLED ')]==
            ['SETTLED '+k for k in phases],'incomplete sequence')
    with (d/'trace.csv').open() as f:
        rows=[{k:v if k=='phase' else float(v) for k,v in row.items()} for row in csv.DictReader(f)]
    require(all(math.isfinite(v) for row in rows for k,v in row.items() if k!='phase'),'invalid feedback')
    t=[r['monotonic_s'] for r in rows]
    require(all(0<b-a<.031 for a,b in zip(t,t[1:])),'control trace gap')
    order=[r['phase'] for i,r in enumerate(rows) if not i or rows[i-1]['phase']!=r['phase']]
    expected=[]
    for k in phases:
        if k!='zero':expected.append(k)
        expected.extend([p+k for p in ('brake_','fixed_','echo_')])
    require(order==expected,'phase order')
    report={'source':'field' if (d/'egm.pcap').exists() else 'simulation',
            'elapsed_s':t[-1]-t[0],'arms':{}}
    def group(k):
        return [r for r in rows if r['phase']==k]
    require(min(r['request_mm_s'] for r in group('compare30'))==-30.,'missing comparison speed')
    for a in 'LR':
        arm={'start_mm':rows[0][a+'_s']}
        for k,goal in [('target100',100.),('return0',0.)]:
            last=group('echo_'+k)[-1]
            err=math.dist([last[a+'_d'+j] for j in 'xyz'],[0.,(.8 if a=='L' else -.8)*goal,.6*goal])
            arm[k+'_last_logged_error_mm']=err
        for phase in ['fixed','echo']:
            g=group(phase+'_compare30')
            require(len(g)>250 and all(r['request_mm_s']==0 for r in g),'missing hold')
            ptp={}
            for j in range(1,8):
                q=[r[a+'_J'+str(j)] for r in g]
                ptp['J'+str(j)]=max(q)-min(q)
            arm[phase]={'duration_s':g[-1]['monotonic_s']-g[0]['monotonic_s'],
                        'ptp_deg':ptp,'end_mm':g[-1][a+'_s']}
        report['arms'][a]=arm
    (d/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    return report
if __name__=='__main__':
    print(json.dumps(analyze(Path(sys.argv[1])),indent=2))
