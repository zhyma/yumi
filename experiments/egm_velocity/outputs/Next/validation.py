"""Generate a local audit of a completed isolated simulation run from its PASS lines."""
from pathlib import Path
import json, sys, re
D=Path(__file__).resolve().parent
W=D.parents[1]/'work/next'
cases=(D/'simulate.sh').read_text().split('${*:-')[1].split('}')[0].split()
passed={}
for name in sys.argv[1:]:
    lines=Path(name).read_text().splitlines()
    for line in lines:
        if not line.startswith('PASS '):continue
        tag,case,folder,_,_,n1,n2=line.split()
        assert case in cases and re.fullmatch(re.escape(case)+r'-[\w-]{8}',folder)
        d=W/folder
        assert (d/'probe.log').stat().st_mtime > (W/'build/probe').stat().st_mtime
        passed[case]=d
assert set(cases)==set(passed),set(cases)-set(passed)
def link(test,file='probe.log'):
    return f'[{test}](../../work/next/{passed[test].name}/{file})'
report=['# 第一轮离线验证','',
        '全部通信仿真在仅有 lo 接口的独立网络命名空间运行。没有向实机发包。详细记录见下方各测试链接。',
        '', '## 完整仿真','',
        '模型检查覆盖 473 个双臂位置与三种开度，共 1419 个组合。路径参考取自上轮停止时的关节角。实机起点仍须重新验证。',
        '', '每行是一次独立仿真，时间不含静止监听与路径检查。续行距离与三维定位误差均取双臂的较大值。','',
        '| 场景 | 时长 (s) | 5 档续行 (mm) | 15 档续行 (mm) | 30 档续行 (mm) | 50 / 100 / 回程误差 (mm) |',
        '|---|---:|---:|---:|---:|---:|']
for test in cases[:4]:
    d=passed[test]
    m=json.loads((d/'metrics.json').read_text())
    assert m['source']=='simulation' and 'PASS_RELEASED' in (d/'probe.log').read_text()
    assert len(m['arms'])==12 and m['duration_s']<51 and m['max_skew_mm']<1.4
    def peak(phase,key):
        vals=[a[key] for a in m['arms'] if a['phase']==phase]
        assert len(vals)==2
        return max(vals)
    distances=' | '.join('%.2f'%peak('event'+str(n),'extra_mm') for n in (5,15,30))
    errors=' / '.join('%.3f'%peak(target,'error_mm') for target in ('target50','target100','return0'))
    for x in m['arms']:
        if 'error_mm' in x:assert x['error_mm']<1
        if 'cruise_mm_s' in x:assert abs(x['cruise_mm_s']/float(x['phase'][5:])-1)<.08
        assert x['total_ptp_deg']<.03
    report.append(f"| {link(test,'metrics.json')} | {m['duration_s']:.2f} | {distances} | {errors} |")
report.extend(['','nominal 为随机触发，early_edge 和 late_edge 是触发区间的两端，mild 注入约 0.022° 峰峰值的短时扰动。所有完整仿真均核对两臂七轴速度、固定目标、反馈回送和高速段边界。','',
'## 异常测试','','所有异常均须被拦截、无自动回程、无成功标志。','',
'| 场景 | 验证项 | 结果 |','|---|---|---|'])
labels='左臂超限 右臂超限 慢振荡 30档漏发 5档漏发 重复事件 高速撤销 写入停顿 监督进程退出 帧序号跳变 反馈失联 关节漂移 非法数值 反馈冻结 跟踪滞后 缺少授权 起始姿态偏差'.split()
assert len(labels)==len(cases)-4
for test,label in zip(cases[4:],labels):
    log=(passed[test]/'probe.log').read_text()
    assert 'BLOCKED' in log and 'PASS_RELEASED' not in log and 'TARGET return0' not in log
    report.append(f'| {link(test)} | {label} | 已拦截 |')
report.extend(['','## 边界与历史记录','',
'早期追加的一次[正常仿真](../../work/next/nominal-k6tuj76g/probe.log)在 15 mm/s 段触发驱动联锁。旧日志无法确定原因。随后增加了帧间隔、跟踪偏差、写入超时和各类边界的诊断，未放宽通信或跟踪限制。两次边界测试还发现仿真器等待回包 2 ms 时发生记帧缺失。已将正常仿真回包等待改为 14 ms，并按序号逐帧核对，实机通信参数未改动。表格仅列复核通过的记录。偶发联锁仍可能导致实机提前结束。','',
'上轮实机记录仅用于[阈值回放](replay.csv)。仿真结果不能代替现场验证，尤其不能作为刹停距离或定位精度保证。'])
(D/'validation.md').write_text('\n'.join(report)+'\n')
