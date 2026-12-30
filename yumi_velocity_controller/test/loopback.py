"""Launch the installed controller with two isolated loopback EGM peers."""
import gc
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time

import egm_pb2 as pb
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from yumi_velocity_controller.msg import DualArmVelocity

if (not __debug__ or {n for _, n in socket.if_nameindex()} != {'lo'}
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
    raise RuntimeError('Requires a private, loopback-only network and LOCALHOST discovery')

ports = (28510, 28511)
history = [[], []]
errors = []
finish = threading.Event()
zero = [0.] * 14
# Different signed commands exercise all fourteen wire slots including external axes.
target = [(-1)**i * (i+1) / 20 for i in range(14)]
chain = (1, 2, 7, 3, 4, 5, 6)
prefix = '/yumi/velocity_controller/'
status = ''
seq = 0


def unpack(field):
    return list(field.joints.joints) + list(field.externalJoints.joints)


def peer(arm):
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0))
            sock.settimeout(.002)
            remote = ('127.0.0.1', ports[arm])
            robot = pb.EgmRobot()
            robot.header.mtype = pb.EgmHeader.MSGTYPE_DATA
            robot.motorState.state = pb.EgmMotorState.MOTORS_ON
            robot.mciState.state = pb.EgmMCIState.MCI_RUNNING
            robot.rapidExecState.state = pb.EgmRapidCtrlExecState.RAPID_RUNNING
            pos = [0.] * 7
            while not finish.is_set():
                start = time.monotonic()
                robot.header.seqno += 1
                robot.feedBack.joints.joints[:] = pos[:6]
                robot.feedBack.externalJoints.joints[:] = pos[6:]
                sock.sendto(robot.SerializeToString(), remote)
                try:
                    data, addr = sock.recvfrom(8192)
                except socket.timeout:
                    pass
                else:
                    assert addr == remote
                    reply = pb.EgmSensor.FromString(data)
                    pos = unpack(reply.planned)
                    if reply.HasField('speedRef'):
                        v = unpack(reply.speedRef)
                        assert len(v) == len(pos) == 7 and max(map(abs, v)) <= 1.000001
                        history[arm].append((time.monotonic_ns(), v, pos))
                finish.wait(max(0, start + .004 - time.monotonic()))
    except BaseException as exc:
        errors.append(exc)


def observe(msg):
    global status
    status = msg.data


def send(values):
    global seq
    seq += 1
    msg = DualArmVelocity(sequence=seq, velocity=[
        math.radians(values[7*a+j-1]) for a in range(2) for j in chain])
    msg.monotonic_ns = time.monotonic_ns()
    publisher.publish(msg)
    return msg


def wait(predicate, timeout=3, step=None):
    end = time.monotonic() + timeout
    while not predicate():
        if errors:
            raise errors[0]
        assert launch.poll() is None and time.monotonic() < end, (
            status, [s[-1:] for s in history], log.name)
        if step:
            step()
        rclpy.spin_once(node, timeout_sec=.006)


def call(action, expected=True):
    client = clients[action]
    assert client.wait_for_service(timeout_sec=2)
    future = client.call_async(Trigger.Request())
    wait(future.done)
    assert future.result().success == expected, (action, status, future.result())


def at(values, n=8):
    return all(len(s) >= n and all(
        abs(row[1][i] - values[7*a+i]) < 1e-6 for row in s[-n:] for i in range(7))
        for a, s in enumerate(history))


def run():
    wait(lambda: status == 'DISABLED' and at(zero) and publisher.get_subscription_count(), 20)
    for _ in range(12):
        send(target)
        rclpy.spin_once(node, timeout_sec=.006)
    assert status == 'DISABLED' and at(zero)
    call('enable')
    wait(lambda: status == 'RUNNING', step=lambda: send(zero))
    wait(lambda: at(target), step=lambda: send(target))
    last = send(target)
    # Replayed messages must not feed the watchdog.
    wait(lambda: status == 'BRAKING TIMEOUT', step=lambda: publisher.publish(last))
    call('reset', False)
    wait(lambda: status == 'FAULT TIMEOUT', step=lambda: send(target))
    assert at(zero)
    for arm, stream in enumerate(history):
        onset = next(t for t, v, _ in stream if t > last.monotonic_ns
                     and abs(v[0]) < abs(target[7*arm]) - 1e-6)
        elapsed = (onset - last.monotonic_ns) / 1e6
        print(f'arm {arm} replay timeout to first lower speedRef {elapsed:.2f} ms')
        assert 90 < elapsed < 145
        braking = [(v, q) for t, v, q in stream if t >= onset]
        assert len(braking) > 12
        for (prev, _), (curr, _) in zip(braking, braking[1:]):
            assert all(abs(x) <= abs(y)+1e-7 for x, y in zip(curr, prev))
        assert all(row[1] == braking[-1][1] for row in braking[-8:])
    call('enable', False)
    call('reset')
    wait(lambda: status == 'DISABLED', step=lambda: send(target))
    assert at(zero)
    call('enable')
    wait(lambda: status == 'RUNNING', step=lambda: send(zero))
    wait(lambda: at(target), step=lambda: send(target))
    call('stop')
    wait(lambda: status == 'DISABLED' and at(zero), step=lambda: send(target))
    call('enable')
    wait(lambda: status == 'RUNNING', step=lambda: send(zero))
    wait(lambda: at(target), step=lambda: send(target))
    # Complete loss of the source, without even a repeated message.
    wait(lambda: status == 'FAULT TIMEOUT' and at(zero))
    call('reset')
    wait(lambda: status == 'DISABLED')
    call('enable')
    wait(lambda: status == 'RUNNING', step=lambda: send(zero))
    wait(lambda: at(target), step=lambda: send(target))
    excessive = target.copy()
    excessive[-1] = 1.1  # Right arm only. Both arms must brake.
    wait(lambda: status == 'FAULT INVALID_VELOCITY' and at(zero),
         step=lambda: send(excessive))
    assert all(len(s) > 100 for s in history)
    print('PASS disabled start, 14 axes, replay, latch, reset, re-enable, stop, silence and overspeed')


rclpy.init()
node = rclpy.create_node('guarded_loopback_probe')
publisher = node.create_publisher(DualArmVelocity, prefix+'commands', 1)
node.create_subscription(String, prefix+'status', observe, 1)
clients = {name: node.create_client(Trigger, prefix+name) for name in ('enable', 'stop', 'reset')}
log = Path('guarded-launch.log')
with log.open('w') as output:
    launch = subprocess.Popen([
        'ros2', 'launch', 'yumi_velocity_controller', 'yumi_egm_velocity.launch.py',
        'robot_ip:=127.0.0.1', 'egm_local_ip:=127.0.0.1',
        f'egm_left_port:={ports[0]}', f'egm_right_port:={ports[1]}'],
        stdout=output, stderr=subprocess.STDOUT, start_new_session=True)
    threads = [threading.Thread(target=peer, args=(a,)) for a in range(2)]
    gc.collect()
    gc.disable()
    try:
        # Match a human confirming EGM after launch, long after any launch timer.
        time.sleep(4)
        assert 'Activating controllers: [ velocity_controller ]' not in log.read_text()
        for th in threads:
            th.start()
        run()
    finally:
        if launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:
                launch.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()
        finish.set()
        for th in threads:
            th.join()
        node.destroy_node()
        rclpy.shutdown()
        gc.enable()
assert launch.returncode == 0 and not errors
assert not any(x in log.read_text() for x in ('EGM fault:', 'EGM braking:', 'process has died'))

lines = log.read_text().splitlines()
def event_time(key):
    hits = [line for line in lines if key in line]
    assert len(hits) == 1, hits
    return float(hits[0].split('[INFO] [')[1].split(']')[0])


hardware = event_time("Successful 'activate' of hardware 'yumiEgmSystem'")
quiet = event_time('14 joints quiet for 500 ms')
activation = event_time('Activating controllers: [ velocity_controller ]')
assert quiet - hardware >= .5 and activation >= quiet
print(f'PASS single handover {activation-hardware:.3f} s after hardware activation')
