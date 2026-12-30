#!/usr/bin/env python3
"""Interactive one-shot +X and return. No autonomous start or fault reset."""
import argparse
import csv
import io
from datetime import datetime
import math
import os
from pathlib import Path
import sys
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
import xacro

from operator_probe import NAMES, Operator, clock, confirm, require
from line_core import Leg, Model
from align_start import Approach, Handover


def model():
    def share(package):
        return Path(get_package_share_directory(package))
    path = share('yumi_description')/'urdf/yumi.urdf.xacro'
    xml = xacro.process_file(str(path), mappings={'yumi_setup': 'default'}).toxml()
    return Model(xml, str(share('yumi_moveit_config')/'config/yumi.srdf'))


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--back-mm', type=float)
    parser.add_argument('--distance-mm', type=float)
    parser.add_argument('--speed-mm-s', type=float)
    parser.add_argument('--one-confirm', action='store_true', help='一次确认后执行完整计划')
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument('--repeat-30', action='store_true',
                          help='对齐指定起点，30 mm/s 往返 100 mm')
    profiles.add_argument('--repeat-10', action='store_true',
                        help='从本轮静止位姿以位置控制对齐指定起点，10 mm/s 往返 100 mm')
    args = parser.parse_args(argv)
    if args.repeat_10 or args.repeat_30:
        if any(v is not None for v in (args.back_mm, args.distance_mm, args.speed_mm_s)):
            parser.error('专用配置固定行程和速度，不接受其他运动参数')
        args.back_mm, args.distance_mm, args.speed_mm_s = 0., 100., (30. if args.repeat_30 else 10.)
        return args
    if args.back_mm is None:
        args.back_mm = 0.
    if args.distance_mm is None:
        args.distance_mm = 100.
    if args.speed_mm_s is None:
        args.speed_mm_s = 2.
    if not ((args.back_mm == 0 or 1 <= args.back_mm <= 14) and
            1 <= args.distance_mm <= 100 and .5 <= args.speed_mm_s <= 4):
        parser.error('后退 0 或 1–14 mm，行程 1–100 mm，速度 0.5–4 mm/s')
    return args


def show(m, q, leg, label):
    start, end = [m.pose(p, True) for p in (q, leg.end)]
    print(f'{label}  world X {start[0]:.2f} → {end[0]:.2f} mm，单程 {leg.duration:.2f}s，'
          f'最小关节余量 {leg.margin:.2f}°，峰值 {leg.peak:.3f}°/s，加速度 {leg.acc:.3f}°/s²')
    print('  右臂各轴变化 ° [1,2,7,3,4,5,6]',
          [round(math.degrees(b-a), 3) for a, b in zip(q[7:], leg.end[7:])])


HEADER = ['stage', 't_s', 'source_ns', 'feedback_ns', 'ref_x_mm', 'ref_v_mm_s',
          'x_mm', 'y_mm', 'z_mm', 'transverse_mm', 'angle_deg', 'left_mm', 'error_mm']
HEADER += [k+'_deg' for k in NAMES] + [k+'_deg_s' for k in NAMES]


class Line(Operator):
    def measured(self):
        return list(map(math.radians, self.q))

    def at_start(self):
        require(max(abs(x-y) for x, y in zip(self.origin, self.measured())) <
                math.radians(.02), '起点变化，请退出并重新预检')

    def move(self, leg, reverse=False):
        name = 'return' if reverse else self.stage
        print(name, '开始')
        self.executor.add_node(self.n)
        try:
            self.track(leg, name, reverse)
        finally:
            self.executor.remove_node(self.n)

    def track(self, leg, name, reverse):
        start = due = clock()
        previous = self.stamp
        while True:
            while clock() < due:
                self.executor.spin_once(timeout_sec=.001)
            # A feedback callback may still be queued at the timer edge.
            # Wait within the existing deadline. Never send twice on one sample.
            while self.stamp == previous and clock() < due+.008:
                self.executor.spin_once(timeout_sec=.001)
            before_check = clock()
            require(before_check-due < .020, f'反馈循环超时 {(before_check-due)*1000:.2f} ms')
            self.check()
            now = clock()
            require(self.state == 'RUNNING' and now-due < .020, '控制状态异常或调度超时')
            require(self.stamp != previous and abs(time.time_ns()-self.stamp) < 20_000_000,
                    '本周期没有新的关节反馈')
            previous = self.stamp
            elapsed = now-start
            t = min(leg.duration, elapsed)
            stamp = time.monotonic_ns()
            u, *row = leg.command(self.measured(), t, reverse)
            require(clock()-now < .005, '计算超时')
            self.publish(u, stamp)
            self.log.writerow([name, elapsed, stamp, self.stamp, *row, *self.q,
                               *map(math.degrees, u)])
            if elapsed >= leg.duration+1.:
                require(row[-1] < .5 and row[5] < .5, '终点位置误差超限')
                print(f'{name} 到点，实测 X {row[2]:.3f} mm，误差 {row[-1]:.3f} mm')
                return
            due = max(due+.01, now+.006)

    def run(self, m, args):
        self.log.writerow(HEADER)
        self.executor = SingleThreadedExecutor()
        repeat = args.repeat_10 or args.repeat_30
        self.expected_limit = 10. if args.repeat_30 else 5. if repeat else 1.
        print(f'使能前静止峰峰值上限 {self.startup_range_deg:g}°')
        self.discover()
        # Wrist posture can change while motors are off. Bind each run to
        # its own verified feedback, then reject movement since that snapshot.
        self.origin = self.measured()
        for arm in (0, 1):
            print('LR'[arm], '° [1,2,7,3,4,5,6]',
                  [round(v, 4) for v in self.q[arm*7:arm*7+7]])
            print('  world → gripper base [mm, xyzw]',
                  [round(v, 5) for v in m.pose(self.origin, bool(arm))])
        print(f'速度 {args.speed_mm_s:g} mm/s。正在检查整条路径，含双臂模型自碰撞。')
        q = self.origin
        if repeat:
            approach = Approach(m, q)
            q = approach.end
            print('右臂对齐量 [1,2,7,3,4,5,6] °',
                  ' '.join(f'{d:+.3f}' for d in approach.delta))
            print(f'位置对齐约 {approach.duration:.2f} s，关节峰值不超过 1°/s')
        if args.back_mm:
            prep = Leg(m, q, -args.back_mm, args.speed_mm_s)
            show(m, q, prep, '预定位')
            q = prep.end
        line = Leg(m, q, args.distance_mm, args.speed_mm_s, args.repeat_10, args.repeat_30)
        show(m, q, line, '前进再返回')
        print('模型不含现场障碍、外接工具或线缆。核对世界 X 方向、整个扫掠空间、人员隔离、急停和唯一控制源。')
        margin = line.margin
        if repeat:
            margin = min(margin, approach.margin)
            handover = Handover(self, approach)
            handover.prepare()
        elif args.back_mm:
            margin = min(margin, prep.margin)
        if args.one_confirm:
            self.verify('DISABLED')
            self.at_start()
            print('本次计划', *(round(m.pose(a, True)[0], 2) for a in (self.origin, q, line.end)),
                  args.speed_mm_s, round(margin, 2))
            deadline = clock() + 45.
            confirm('RUN', '已核对现场净空、停止装置及上述路径，执行本次完整计划。')
            require(clock() < deadline, '确认过期')
        if repeat:
            if not args.one_confirm:
                confirm('ALIGN', '先用右臂位置控制对齐指定起点，停稳后等待下一次确认。')
            handover.execute()
            self.origin = self.measured()
            # Recheck with the actual stationary left arm and the fixed right-arm design.
            q = self.origin[:7] + approach.end[7:]
            line = Leg(m, q, args.distance_mm, args.speed_mm_s, args.repeat_10, args.repeat_30)
            show(m, q, line, '对齐后复核往返')
        if args.back_mm:
            if not args.one_confirm:
                confirm('BACK', '仅执行上述后退预定位，停稳后等待下一次确认。')
            self.begin('back')
            self.at_start()
            self.move(prep)
            self.finish()
            print('预定位完成，正在复核起点')
            self.verify('DISABLED', stopped=True)
            require(prep.command(self.measured(), prep.duration, False)[-1] < .5,
                    '预定位停稳后误差过大')
            self.origin = self.measured()
            require(max(abs(a-b) for a, b in zip(self.origin, prep.end)) < math.radians(.05),
                    '预定位后关节偏差过大')
            line = Leg(m, self.origin, args.distance_mm, args.speed_mm_s)
            show(m, self.origin, line, '从实测起点重新规划前进和返回')
        if not args.one_confirm:
            confirm('LINE', '确认现场条件及两臂静止，执行一次前进、停留 1 秒、返回测试起点。')
        self.begin('out')
        self.at_start()
        if repeat:
            approach.verify(self.measured(), approach.end, settled=True)
        self.move(line)
        self.move(line, reverse=True)
        self.finish()
        self.verify('DISABLED', stopped=True)
        final = line.command(self.measured(), line.duration, True)
        require(final[-1] < .5, '回程停稳后误差过大')
        print(f'完成一次往返，停稳后回位误差 {final[-1]:.3f} mm。控制器 DISABLED。')


def main():
    args = arguments()
    require(os.isatty(0) and os.getenv('ROS_DOMAIN_ID') == '86' and
            os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST',
            '仅允许现场交互终端、指定本机域')
    m = model()
    name = Path('logs') / datetime.now().strftime('line-%Y%m%d-%H%M%S-%f.csv')
    name.parent.mkdir(exist_ok=True)
    print('记录文件', name.resolve())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('yumi_right_line')
    try:
        with name.open('x', newline='') as stream:
            # No filesystem writes while streaming. Also flush on guarded abort.
            buffer = io.StringIO()
            op = Line(node, csv.writer(buffer))
            try:
                op.run(m, args)
            except EOFError:
                print('已取消，无自动回位。')
                return 2
            except (Exception, KeyboardInterrupt) as exc:
                print('中止，请按现场规程确认安全停止。', repr(exc))
                return 1
            finally:
                op.cleanup()
                stream.write(buffer.getvalue())
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print('接收端仍须在机器人侧停机并确认停稳后单独关闭。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
