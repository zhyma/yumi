"""Summarize actual isolated test outputs and retain the failure logs."""
from pathlib import Path
import sys,json,re
from analyze import analyze
D=Path(__file__).resolve().parent
W=D.parents[1]/'work/round2-050'
cases=(D/'simulate.sh').read_text().split('${*:-')[1].split('}')[0].split()
found={}
for arg in sys.argv[1:]:
    for line in Path(arg).read_text().splitlines():
        if not line.startswith('PASS '):continue
        _,key,name=line.split()
        assert key in cases and re.fullmatch(re.escape(key)+r'-[\w-]{8}',name)
        d=W/name
        assert (d/'probe.log').stat().st_mtime>(W/'build/probe').stat().st_mtime
        found[key]=d
assert set(cases)==set(found),set(cases)-set(found)
labels=['正常','提前换速、稍后转向','末段持续振荡','峰峰值越限','监督中断','右臂反馈跳帧','起点错误','未授权','转向指令漏发','换速指令重复','指令过早','指令过晚']
assert len(labels)==len(cases)
lines=['# 第二轮隔离验证','', '| 场景 | 结果 | 记录 |','|---|---|---|']
for key,label in zip(cases,labels):
    d=found[key]
    log=(d/'probe.log').read_text()
    prefix='../../work/round2-050/'+d.name
    if key in cases[:3]:
        m=analyze(d)
        assert m['source']=='simulation'
        assert all(a['speed_check'] and a['stationary_drift_mm']<1 and a['return_error_mm']<1 for a in m['arms'].values())
        detail='完成 %.2f s，左 / 右回位误差 %.3f / %.3f mm'%(m['elapsed_s'],*(m['arms'][a]['return_error_mm'] for a in 'LR'))
        if key=='nominal':nominal=m
        if key=='swing':assert .04<m['arms']['L']['echo_ptp_deg'][6]<.043
        link=f'[指标]({prefix}/metrics.json) · [控制轨迹]({prefix}/trace.csv)'
    else:
        assert 'BLOCKED' in log and 'PASS_RELEASED' not in log
        detail='已锁定，未重试'
        link=f'[日志]({prefix}/probe.log)'
    lines.append(f'| {label} | {detail} | {link} |')
lines.extend(['','## 正常仿真速度','', '按关节反馈正运动学求夹爪基座位移，在各匀速段内取约 65 ms 差分速度的中位数。单位 mm/s。','',
    '| 手臂 | +X | 外展 | 换速后 | 上升 | 下降 | 内收末段 | −X |','|---|---:|---:|---:|---:|---:|---:|---:|'])
for a in 'LR':
    data=nominal['arms'][a]
    lines.append('| '+('左' if a=='L' else '右')+' | '+' | '.join(f'{x:.2f}' for x in data['plateaus_mm_s'])+' |')
lines.extend(['','[模型复核](../../work/round2-050/build.log) · [授权和监督测试](../../work/round2-050/supervisor.log)',
    '', '[启动静止检查验证](validation.md)'])
(D/'full-suite.md').write_text('\n'.join(lines)+'\n')
print('PASS',len(found),found['nominal'])
