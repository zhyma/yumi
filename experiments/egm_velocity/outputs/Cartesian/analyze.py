"""Event metrics from sampled joint feedback, expressed in the URDF base frame."""
import csv, sys, json, statistics as st
from pathlib import Path
D=Path(sys.argv[1])
rows=[{k:(v if k=='phase' else float(v)) for k,v in r.items()} for r in csv.DictReader((D/'trace.csv').open())]
report={'duration_s':rows[-1]['monotonic_s']-rows[0]['monotonic_s'],
        'max_joint_error_deg':max(r['joint_error_deg'] for r in rows),
        'max_skew_mm':max(abs(r['L_s']-r['R_s']) for r in rows),
        'max_gap_increase_mm':max(r['spread_mm'] for r in rows),
        'events':[]}
for name,sign in [('outward',1),('inward',-1)]:
    move=[x for x in rows if x['phase']==name]
    stop=[x for x in rows if x['phase']=='stop_'+name]
    assert len(move)>500 and len(stop)>80 and len(move)+len(stop)>800
    for a in ['L','R']:
        key=a+'_s'
        s0=stop[0][key];time0=stop[0]['monotonic_s']
        peak=max(stop,key=lambda x:sign*x[key])
        end=st.median(x[key] for x in stop[-20:])
        speed=[sign*(move[i][key]-move[i-25][key])/(move[i]['monotonic_s']-move[i-25]['monotonic_s'])
               for i in range(25,len(move)) if abs(move[i]['request_mm_s'])>14.9]
        m={'event':name,'arm':a,'trigger_gap_mm':stop[0]['spread_mm'],'trigger_s_mm':s0,
           'peak_extra_mm':sign*(peak[key]-s0),'peak_time_ms':1000*(peak['monotonic_s']-time0),
           'settled_s_mm':end,'cruise_mm_s':st.median(speed),
           'xyz_mm':[stop[-1][a+'_'+c] for c in ['dx','dy','dz']],
           'max_cross_track_mm':max(r[a+'_off'] for r in move+stop),
           'max_rotation_deg':max(r[a+'_rotation_deg'] for r in move+stop)}
        report['events'].append(m)
(D/'metrics.json').write_text(json.dumps(report,indent=2)+'\n')
print('Metrics saved',D/'metrics.json')
