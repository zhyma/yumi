"""Estimates based on sampled feedback and reference. No smoothing across stop events."""
import csv,sys,json,math
from pathlib import Path
D=Path(sys.argv[1])
rows=list(csv.DictReader(open(D/'trace.csv')))
stats=[]
for phase,arms in [('single','R'),('dual','LR'),('reverse','LR')]:
    moving=[r for r in rows if r['phase']==phase]
    stopped=[r for r in rows if r['phase']=='stop_'+phase]
    if not moving or not stopped:raise RuntimeError('incomplete '+phase)
    for a in arms:
        def series(field, data):return [float(r[a+'_'+field]) for r in data]
        # The last moving sample triggered the decision; zero is requested on the following tick.
        times=[float(r['monotonic_s']) for r in [moving[-1],*stopped]]
        fb=series('feedback',[moving[-1],*stopped])
        speed=series('speed',[moving[-1],*stopped])
        direction=math.copysign(1,speed[0])
        desired=series('plan',moving)
        actual=series('feedback',moving)
        t=[float(r['monotonic_s']) for r in moving]
        point=(desired[0]+desired[-1])/2
        def crossing(x):
            for i in range(1,len(x)):
                if direction*(x[i]-point)>=0 and x[i]!=x[i-1]:
                    return t[i-1]+(point-x[i-1])*(t[i]-t[i-1])/(x[i]-x[i-1])
            raise ValueError('missing crossing')
        settled=next(i for i in range(len(fb)) if times[-1]-times[i]>.15 and
                     all(abs(y-fb[-1])<.01 for y in fb[i:]))
        # Trailing differences, not a physical braking onset detector.
        import statistics
        allq=actual+fb[1:]
        allt=t+times[1:]
        window=8
        def rate(i):
            return direction*(allq[i]-allq[i-window])/(allt[i]-allt[i-window])
        cruise=statistics.median(rate(i) for i in range(len(t)-32,len(t)))
        onset=next((i for i in range(len(t),len(allt)-2) if
                    all(rate(k)<.8*cruise for k in (i,i+1,i+2))),None)
        stats.append(dict(phase=phase,arm=a,
            trigger_to_zero_request_ms=round(1000*(times[1]-times[0]),2),
            cruise_abs_deg_s=round(cruise,4),
            below_80pct_ms=round(1000*(allt[onset]-times[0]),2) if onset is not None else None,
            midpoint_lag_ms=round(1000*(crossing(actual)-crossing(desired)),2),
            command_zero_ms=round(1000*(times[next(i for i,x in enumerate(speed) if x==0)]-times[0]),2),
            settled_band_ms=round(1000*(times[settled]-times[0]),2),
            extra_travel_deg=round(max(direction*(y-fb[0]) for y in fb),5),
            max_following_error_deg=round(max(abs(x-y) for x,y in zip(desired,actual)),5)))
(D/'metrics.json').write_text(json.dumps(stats,indent=2)+'\n')
print('Metrics:',D/'metrics.json')
