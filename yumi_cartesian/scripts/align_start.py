"""One right-arm position approach with exclusive controller handover."""
import math
import time

from controller_manager_msgs.srv import ConfigureController, ListControllers, LoadController, SwitchController
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rclpy.qos import QoSProfile
from std_msgs.msg import Float64MultiArray

from operator_probe import NAMES, clock, require

# First "out" sample of the approved 2 mm/s line (20261229-145401-499557).
# Fixed design data, never taken from the most recent file. Chain 1,2,7,3,4,5,6.
START_DEG = (88.30477905273438, -140.8024139404297, -41.329132080078125,
             29.217626571655277, .3304358720779419, -11.350117683410645, -.31939855217933655)
LIMIT_DEG = (5., 5., 5., 5., 10., 10., 10.)
POS = 'joint_group_pos_controller_r'
VEL = 'velocity_controller'
MANAGER = '/yumi/controller_manager/'
TOPIC = '/yumi/' + POS + '/commands'


def offset(q):
    require(len(q) == 14 and all(map(math.isfinite, q)), '起点反馈无效')
    diff = [goal-math.degrees(a) for goal, a in zip(START_DEG, q[7:])]
    for name, d, bound in zip(NAMES[7:], diff, LIMIT_DEG):
        require(abs(d) <= bound+1e-10, f'{name} 对齐量 {d:.3f}° 超出 {bound:g}°')
    return diff


class Approach:
    def __init__(self, model, origin):
        self.m = model
        self.origin = list(origin)
        self.delta = offset(origin)
        self.end = list(origin[:7]) + list(map(math.radians, START_DEG))
        # Quintic easing has peak slope 1.875 and zero endpoint speed/acceleration.
        self.duration = max(2., 1.875 * max(map(abs, self.delta)))
        count = math.ceil(self.duration/.02)
        self.margin = min(model.check_alignment(self.at(i*self.duration/count))
                          for i in range(count+1))
        self.left = model.pose(self.origin, False)
        self.goal = model.pose(self.end, True)

    def at(self, t):
        x = min(1., max(0., t/self.duration))
        s = x*x*x*(10+x*(-15+6*x))
        return [a+(b-a)*s for a, b in zip(self.origin, self.end)]

    def verify(self, q, target, settled=False):
        require(len(q) == 14 and all(map(math.isfinite, q)), '位置控制反馈无效')
        for i, (x, y) in enumerate(zip(q, target)):
            bound = .08 if i < 7 else (.05 if settled else .20)
            require(abs(x-y) < math.radians(bound), f'{NAMES[i]} 位置跟踪偏差过大')
        require(math.dist(self.left[:3], self.m.pose(q, False)[:3]) < .5, '左臂漂移')
        if settled:
            pose = self.m.pose(q, True)
            dot = abs(sum(x*y for x, y in zip(pose[3:], self.goal[3:])))
            require(math.dist(pose[:3], self.goal[:3]) < .5 and
                    2*math.acos(min(1., dot)) < math.radians(.15), '位置对齐未到点')


class Handover:
    def __init__(self, op, plan):
        self.op, self.plan = op, plan
        self.switcher = op.n.create_client(SwitchController, MANAGER+'switch_controller')
        self.pub = None

    def call(self, client, req, limit=3.):
        op = self.op
        op.spin(2., goal=client.service_is_ready)
        f = client.call_async(req)
        op.spin(limit, goal=f.done)
        result = f.result()
        require(result is not None and getattr(result, 'ok', True),
                '控制器请求失败 '+client.srv_name+' '+getattr(result, 'message', ''))
        return result

    def switch(self, start=None, stop=None):
        # Never claim position and velocity interfaces in the same transaction.
        req = SwitchController.Request(strictness=SwitchController.Request.STRICT,
                                       timeout=Duration(seconds=1).to_msg())
        if start:
            req.activate_controllers = [start]
        if stop:
            req.deactivate_controllers = [stop]
        self.call(self.switcher, req)

    def controllers(self, expected):
        items = self.call(self.op.listing, ListControllers.Request()).controller
        active = {c.name for c in items if c.state == 'active'}
        require(active == set(expected) | {'joint_state_broadcaster'}, '活动控制器异常 '+str(active))
        return {c.name: c for c in items}

    def prepare(self):
        op = self.op
        require(POS not in self.controllers([VEL]) and op.n.count_publishers(TOPIC) == 0,
                '位置控制器或指令源已存在，取消本轮')
        for srv, name in [(LoadController, 'load_controller'),
                          (ConfigureController, 'configure_controller')]:
            self.call(op.n.create_client(srv, MANAGER+name), srv.Request(name=POS))
        c = self.controllers([VEL])[POS]
        require(c.state == 'inactive' and c.type == 'position_controllers/JointGroupPositionController',
                '位置控制器类型或初始状态异常')
        params = op.n.create_client(GetParameters, '/yumi/'+POS+'/get_parameters')
        names = self.call(params, GetParameters.Request(names=['joints'])).values[0]
        require(list(names.string_array_value) == NAMES[7:], '位置控制器轴序不符')
        qos = QoSProfile(depth=1, lifespan=Duration(nanoseconds=20_000_000))
        self.pub = op.n.create_publisher(Float64MultiArray, TOPIC, qos)
        op.spin(2., goal=lambda: self.pub.get_subscription_count() == 1)
        self.unique()

    def unique(self):
        require(self.op.n.count_publishers(TOPIC) == 1 and self.pub.get_subscription_count() == 1,
                '位置指令源或订阅者数量异常')

    def stream(self):
        op, plan = self.op, self.plan
        t0 = due = clock()
        prev = op.stamp
        last = plan.origin
        while True:
            op.spin(max(0., due-clock()))
            if op.stamp == prev:
                op.spin(.008, goal=lambda: op.stamp != prev)
            op.check()
            self.unique()
            now = clock()
            require(now-due < .020 and op.state == 'INACTIVE' and
                    abs(time.time_ns()-op.stamp) < 20_000_000, '位置控制调度或反馈异常')
            prev = op.stamp
            q = op.measured()
            plan.verify(q, last)
            target = plan.at(now-t0)
            require(max(abs(a-b) for a, b in zip(target, last)) < math.radians(.03),
                    '位置参考增量过大')
            # One absolute setpoint only. No queued trajectory remains on source loss.
            self.pub.publish(Float64MultiArray(data=target[7:]))
            last = target
            if now-t0 >= plan.duration+.65:
                plan.verify(q, plan.end, settled=True)
                return
            due = max(due+.01, now+.006)

    def wait_released(self):
        # The driver observes raw EGM frames independently. Never retry a switch.
        op = self.op
        started = clock()
        previous = op.stamp
        first = None
        while clock()-started < 4.:
            op.spin(.020, True, allowed={'INACTIVE'}, goal=lambda: op.stamp != previous)
            op.check()
            require(op.state == 'INACTIVE' and abs(time.time_ns()-op.stamp) < 20_000_000,
                    '交接反馈过期或控制状态异常')
            self.plan.verify(op.measured(), self.plan.end, settled=True)
            if first is None or not 0 < op.stamp-previous < 20_000_000:
                first, lo, hi = op.stamp, op.q.copy(), op.q.copy()
            previous = op.stamp
            lo = list(map(min,lo,op.q))
            hi = list(map(max,hi,op.q))
            span = [b-a for a,b in zip(lo,hi)]
            if max(span) >= op.startup_range_deg:
                print(f'交接静止重新计时 {NAMES[span.index(max(span))]} 变化 {max(span):.4f}°')
                first = None
            elif op.stamp-first >= 1_000_000_000 and clock()-started >= 1.:
                print(f'交接前 14 轴连续静止 1 秒，最大变化 {max(span):.4f}°')
                return
        raise RuntimeError('位置释放后未获得连续静止反馈，取消速度接管')

    def execute(self):
        op = self.op
        op.verify('DISABLED')
        op.at_start()
        self.unique()
        self.switch(stop=VEL)
        op.spin(1., goal=lambda: op.state == 'INACTIVE')
        self.controllers([])
        op.at_start()
        claimed = False
        try:
            claimed = True
            self.switch(start=POS)
            c = self.controllers([POS])[POS]
            require(set(c.claimed_interfaces) == {n+'/position' for n in NAMES[7:]} and
                    not c.is_async and c.update_rate == 250, '位置接口或更新率不符')
            op.spin(.15, True, allowed={'INACTIVE'})
            op.at_start()
            print('位置对齐开始')
            self.stream()
            self.switch(stop=POS)
            claimed = False
        finally:
            if claimed:
                print('位置对齐中止，尝试释放位置控制器。请在机器人侧确认停稳。')
                self.switch(stop=POS)
        print('位置对齐完成，重新核对静止反馈')
        self.controllers([])
        # Driver collects its own quiet window only with all motion interfaces released.
        self.wait_released()
        self.controllers([])
        op.check()
        require(op.state == 'INACTIVE' and abs(time.time_ns()-op.stamp) < 20_000_000,
                '速度接管前反馈过期或控制状态异常')
        self.plan.verify(op.measured(), self.plan.end, settled=True)
        self.switch(start=VEL)
        op.spin(2., goal=lambda: op.state == 'DISABLED')
        op.verify('DISABLED')
        self.plan.verify(op.measured(), self.plan.end, settled=True)
