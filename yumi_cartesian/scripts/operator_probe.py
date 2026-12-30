"""ROS admission and stop protocol shared with the local commissioning procedure."""
import math
import time

import rclpy
from controller_manager_msgs.srv import ListControllers
from rcl_interfaces.srv import GetParameters
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from yumi_velocity_controller.msg import DualArmVelocity

PREFIX = '/yumi/velocity_controller/'
NAMES = [f'yumi_joint_{j}_{arm}' for arm in 'lr' for j in (1, 2, 7, 3, 4, 5, 6)]
J6 = NAMES.index('yumi_joint_6_r')
clock = time.monotonic


def require(ok, why):
    if not ok:
        raise RuntimeError(why)


def confirm(word, prompt):
    if input(f'\n{prompt}\n输入 {word} 继续，直接回车退出 > ').strip() != word:
        raise EOFError


class Operator:
    expected_limit = 1.0
    startup_range_deg = .1

    def __init__(self, node, writer):
        self.n, self.log = node, writer
        self.start = clock()
        self.state, self.q = '', None
        self.ts = self.tq = self.stamp = 0
        self.seq = 0
        self.stage = 'check'
        self.active = False
        self.pub = None
        self.services = {s: node.create_client(Trigger, PREFIX+s)
                         for s in ('enable', 'stop', 'reset')}
        self.listing = node.create_client(ListControllers, '/yumi/controller_manager/list_controllers')
        self.params = node.create_client(GetParameters, PREFIX+'get_parameters')
        node.create_subscription(String, PREFIX+'status', self.status, 1)
        node.create_subscription(JointState, '/yumi/joint_states', self.joints,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def status(self, msg):
        self.ts = clock()
        if self.state != msg.data:
            self.state = msg.data
            print(f'  {self.ts-self.start:.3f}s  {self.state}')

    def joints(self, msg):
        t = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if t <= self.stamp or abs(time.time_ns()-t) > 60_000_000:
            return
        require(len(msg.name) == len(msg.position) == len(set(msg.name)) == 14
                and set(msg.name) == set(NAMES), '关节名称或数量异常')
        q = dict(zip(msg.name, msg.position))
        self.q = [math.degrees(q[name]) for name in NAMES]
        require(all(map(math.isfinite, self.q)), '关节反馈非有限值')
        self.stamp, self.tq = t, clock()

    def check(self):
        require(clock()-self.tq < .060 and clock()-self.ts < .090, '状态或关节反馈中断')
        require(self.n.count_publishers(PREFIX+'commands') == 1
                and self.pub.get_subscription_count() == 1, '指令源或订阅者数量异常')
        require(self.n.count_publishers(PREFIX+'status') == 1 and
                self.n.count_publishers('/yumi/joint_states') == 1, '反馈源数量异常')

    def send(self, speed=0.):
        self.publish([0.]*14)

    def publish(self, values, stamp=None):
        self.seq += 1
        msg = DualArmVelocity(sequence=self.seq, velocity=values)
        msg.monotonic_ns = stamp or time.monotonic_ns()
        self.pub.publish(msg)

    def spin(self, seconds, check=False, speed=None, allowed=None, goal=None):
        end = clock()+seconds
        due = clock()
        while clock() < end:
            if check:
                self.check()
            if allowed:
                require(self.state in allowed, '控制器状态异常 '+self.state)
            if goal and goal():
                return
            now = clock()
            if speed is not None and due <= now < end:
                require(now-due < .035, '指令循环调度延迟过大')
                self.send(speed)
                due = now+.010
            rclpy.spin_once(self.n, timeout_sec=.002)
        if goal:
            require(goal(), '未在期限内得到预期响应，当前状态 '+self.state)

    def rpc(self, client, request, streaming=False):
        require(client.service_is_ready(), '服务不可用 '+client.srv_name)
        future = client.call_async(request)
        self.spin(.45 if streaming else 1., check=streaming,
                  speed=0. if streaming else None, goal=future.done)
        return future.result()

    def trigger(self, action, streaming=False):
        print(action)
        reply = self.rpc(self.services[action], Trigger.Request(), streaming)
        require(reply.success, action+' 被拒绝 '+reply.message)

    def verify(self, expected, *, stopped=False):
        self.spin(.35)
        self.check()
        items = self.rpc(self.listing, ListControllers.Request()).controller
        active = {c.name: c for c in items if c.state == 'active'}
        require(set(active) == {'velocity_controller', 'joint_state_broadcaster'},
                '请检查活动控制器 '+str(list(active)))
        c = active['velocity_controller']
        require(c.type == 'yumi_velocity_controller/YumiVelocityController'
                and set(c.claimed_interfaces) == {j+'/velocity' for j in NAMES}
                and not c.is_async and c.update_rate == 250, '控制器类型、频率或接口不符')
        a, b, c_range = self.rpc(self.params, GetParameters.Request(
            names=['command_timeout_ms', 'max_velocity_deg_s', 'startup_range_deg'])).values
        require(c_range.double_value == self.startup_range_deg, '启动静止阈值不符')
        require(a.integer_value == 100 and b.double_value == self.expected_limit, '超时或速度上限不符')
        require(all(s.service_is_ready() for s in self.services.values()), '人工控制服务不完整')
        lo = self.q.copy()
        hi = self.q.copy()
        end = clock()+.50
        while clock() < end:
            self.spin(.004, True, allowed={expected})
            lo = list(map(min, lo, self.q))
            hi = list(map(max, hi, self.q))
        span = max(y-x for x, y in zip(lo, hi))
        limit = .03 if stopped else self.startup_range_deg
        require(span < limit, f'静止检查未通过 {span:.4f}° / {limit:g}°')
        print(f'  14 轴静止检查通过，右 J6 当前 {self.q[J6]:+.4f}°')

    def begin(self, stage):
        self.stage = stage
        self.verify('DISABLED')
        self.at_start()
        self.spin(.30, True, 0., {'DISABLED'})
        self.active = True
        self.trigger('enable', True)
        self.spin(.45, True, 0., {'DISABLED', 'READY', 'RUNNING'},
                  lambda: self.state == 'RUNNING')
        self.spin(.4, True, 0., {'RUNNING'})

    def finish(self):
        self.spin(.45, True, 0., {'RUNNING'})
        self.trigger('stop', True)
        self.spin(3., True, 0., {'RUNNING', 'STOPPING', 'DISABLED'},
                  lambda: self.state == 'DISABLED')
        self.active = False
        self.spin(.35, True, allowed={'DISABLED'})

    def discover(self):
        # Discovery can take several seconds on a new ROS graph. Only wait
        # before any enable, never extend the in-session freshness thresholds.
        print('等待本机控制器、状态和反馈，最长 12 秒。')
        self.spin(12., goal=lambda: self.q is not None and self.state == 'DISABLED'
                  and all(s.service_is_ready() for s in
                          [self.listing, self.params, *self.services.values()]))
        self.spin(.5)
        require(self.n.count_publishers(PREFIX+'commands') == 0, '已有速度指令源')
        self.pub = self.n.create_publisher(DualArmVelocity, PREFIX+'commands', 1)
        self.spin(5., goal=lambda: self.pub.get_subscription_count() > 0)
        self.verify('DISABLED')

    def cleanup(self):
        if self.active:
            print('异常退出，尝试发零速与 stop。不能据此确认停稳，请立即核对机器人侧。')
            try:
                self.send()
                self.services['stop'].call_async(Trigger.Request())
                for _ in range(20):
                    self.send()
                    rclpy.spin_once(self.n, timeout_sec=.005)
                    time.sleep(.005)
            except BaseException as exc:
                print('软件停止无法确认', exc)
