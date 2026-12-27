"""Post-capture diagnostics. No sockets, actuator commands or decisions."""
import csv, json, math, re, sys
from pathlib import Path

MARK=.1

def summarize(folder, dest=None):
    d=Path(folder)
    out=Path(dest) if dest else d
    stats={}
    notes=[]
    def record(stage,axis,t,q,target):
        if not all(map(math.isfinite,(t,q,target))):
            raise ValueError('invalid angle or time at '+axis)
        key=stage+' '+axis
        s=stats.setdefault(key,dict(n=0,min_deg=q,max_deg=q,range_deg=0.,offset_deg=0.,
                                     range_s=t,offset_s=t,first_mark_s=None))
        s['n']+=1
        s['min_deg']=min(s['min_deg'],q)
        s['max_deg']=max(s['max_deg'],q)
        span=s['max_deg']-s['min_deg']
        if span>s['range_deg']:
            s.update(range_deg=span,range_s=t)
        if abs(q-target)>abs(s['offset_deg']):
            s.update(offset_deg=q-target,offset_s=t)
        if s['first_mark_s'] is None and max(span,abs(q-target))>=MARK:
            s['first_mark_s']=t
    ref=d/'reference.txt'
    if not ref.exists(): ref=d.parent/'reference.txt'
    if (d/'frames.csv').exists() and ref.exists():
        base={k:float(x) for k,x,_ in map(str.split,ref.read_text().splitlines())}
        start=None
        with (d/'frames.csv').open() as f:
            for r in csv.reader(f):
                if not r or r[0]=='pc_epoch_ns':continue
                if len(r)<23 or r[8]!='1':
                    notes.append('存在无效帧或残行')
                    continue
                if r[1].endswith('_tx') and any(r[16:23]):break
                if not r[1].endswith('_rx'):continue
                arm=r[1][0]
                if start is None:start=int(r[0])
                t=(int(r[0])-start)/1e9
                for i,q in enumerate(r[9:16],1):
                    record('启动',arm+' J'+str(i),t,float(q),base[f'yumi_joint_{i}_{arm.lower()}'])
    if (d/'trace.csv').exists():
        t0=None
        with (d/'trace.csv').open() as f:
            for r in csv.DictReader(f):
                if None in r or None in r.values():
                    notes.append('轨迹中有残行')
                    continue
                if t0 is None:t0=float(r['monotonic_s'])
                if r['phase'] not in ('fixed','echo'):continue
                for a in 'LR':
                    for j in range(1,8):
                        record('停稳',f'{a} J{j}',float(r['monotonic_s'])-t0,
                               float(r[f'{a}_J{j}']),float(r[f'{a}_fixed_J{j}']))
    if (d/'summary.json').exists():
        streams=json.loads((d/'summary.json').read_text())
        for k in ('L_rx','R_rx','L_tx','R_tx'):
            if k not in streams:
                notes.append(k+' 无记录')
                continue
            s=streams[k]
            if s['bad'] or s['seq_discontinuities'] or s['max_gap_ms']>=35:
                notes.append(f"{k} 坏帧 {s['bad']}，序号中断 {s['seq_discontinuities']}，最大间隔 {s['max_gap_ms']:.3f} ms")
    for filename,tags in [('probe.log',('BLOCKED','EGM fault:','[ERROR]')),('model.log',('PASS Round2',))]:
        if not (d/filename).exists():continue
        for line in (d/filename).read_text(errors='replace').splitlines():
            if not any(tag in line for tag in tags):continue
            if filename=='model.log':
                angle=float(line.split('rotation deg ')[1].split()[0])
                if angle>=MARK:notes.append(f'模型姿态误差 {angle:.6f}°')
            else:
                fault=re.search(r'hold \w+ on axis (\d+) \(([\d.eE+-]+) deg ptp, ([\d.eE+-]+) deg deviation\)',line)
                if fault:
                    i=int(fault[1])-1
                    axis=('L' if i<7 else 'R')+f' J{i%7+1}'
                    notes.append(f'驱动层记录 {axis} 峰峰值 {fault[2]}°，偏差 {fault[3]}°。触发帧可能未写入下方轨迹表。')
                notes.append(line)
    lines=['# 角度与采集异常','', '启动从首帧反馈计时，截止首个带速度参考的回包。停稳从控制轨迹首行计时，合并运动后固定与回送阶段。偏差分别对任务零点、停稳固定参考计算。每臂保留峰峰值最大轴，并列出达到 0.1° 标记线的所有轴。','',
           '| 阶段与轴 | 峰峰值 ° | 达到峰峰值 s | 最大绝对偏差带符号 ° | 偏差时刻 s | 首次标记 s |',
           '|---|---:|---:|---:|---:|---:|']
    for phase in ('启动','停稳'):
        for arm in 'LR':
            axes=[k for k in stats if k.startswith(phase+' '+arm+' ')]
            if not axes:continue
            worst=max(axes,key=lambda k:stats[k]['range_deg'])
            for k in axes:
                s=stats[k]
                if k!=worst and s['first_mark_s'] is None:continue
                mark='—' if s['first_mark_s'] is None else "%.3f"%s['first_mark_s']
                lines.append(f"| {k} | {s['range_deg']:.6f} | {s['range_s']:.3f} | {s['offset_deg']:+.6f} | {s['offset_s']:.3f} | {mark} |")
    for item in notes:
        if item.startswith('驱动层记录'):lines.insert(2,'**'+item+'**\n')
    if not stats:notes.append('无可统计的启动或停稳采样')
    if notes:lines+=['','## 记录事项','']+['- '+x for x in dict.fromkeys(notes)]
    lines+=['','停稳数据使用控制轨迹采样，可能遗漏两次采样间的峰值。中止原因以原始日志为准。标记仅用于复核。']
    (out/'anomalies.json').write_text(json.dumps(dict(axes=stats,notes=list(dict.fromkeys(notes))),indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    (out/'anomalies.md').write_text('\n'.join(lines)+'\n')
    print('\n'.join(lines[2:]),flush=True)
    return stats

if __name__=='__main__':summarize(*sys.argv[1:])
