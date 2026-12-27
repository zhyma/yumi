"""Isolated ROS 2 controller -> hardware plugin -> two synthetic ABB peers."""
import csv
import gc
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess as sp
import threading
import time
import xml.etree.ElementTree as ET

import egm_pb2 as pb
import rclpy
from ament_index_python.packages import get_package_share_directory as share
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float64MultiArray, String

if not __debug__ or {n for _, n in socket.if_nameindex()} != {'lo'} or (
        os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
    raise RuntimeError('Private network namespace with loopback only required')

endurance = os.environ.get('EGM_ENDURANCE') == '1'
launch_test = os.environ.get('EGM_LAUNCH_TEST') == '1'
assert not (endurance and launch_test), 'Run the launch and endurance checks separately'
root = Path.cwd()
os.chdir(os.environ['V1_RUN'])
for package in ('yumi_description', 'yumi_control', 'yumi_egm_hw'):
    assert Path(share(package)).resolve().is_relative_to(root / 'install')
config = Path(share('yumi_control')) / 'config'
ports = (26510, 26511)
chain = (1, 2, 7, 3, 4, 5, 6)
arms = ('l', 'r')
stop = threading.Event()
errors = []
samples = [[], []]
zero = [0.] * 14
start = time.monotonic()


def robot_description(enable):
    cmd = ['xacro', str(Path(share('yumi_description')) / 'urdf/yumi.urdf.xacro'),
           'enable_ros2_control:=true', 'hardware_plugin:=yumi_egm_hw/YumiEgmSystem',
           'robot_ip:=127.0.0.1', f'egm_left_port:={ports[0]}', f'egm_right_port:={ports[1]}']
    if enable:
        cmd.append('egm_velocity:=true')
    xml = sp.check_output(cmd, text=True)
    joints = ET.fromstring(xml).findall('./ros2_control/joint')
    assert len(joints) == 14
    for joint in joints:
        assert [c.get('name') for c in joint.findall('command_interface')] == (
            ['position', 'velocity'] if enable else ['position'])
    if enable and not (endurance or launch_test):
        # V1 exercises a per-joint 10 deg/s clamp at 15 deg/s input. Keep
        # these synthetic limits and the fast ramp out of the plugin defaults.
        model = ET.fromstring(xml)
        hardware = model.find('./ros2_control/hardware')
        for name, value in [('max_speed_deg_s', '15'), ('max_acceleration_deg_s2', '40')]:
            ET.SubElement(hardware, 'param', name=name).text = value
        for joint in joints:
            model.find("./joint[@name='%s']/limit" % joint.get('name')).set('velocity', str(math.radians(10)))
        xml = ET.tostring(model, encoding='unicode')
    return xml


def unpack(field):
    assert len(field.joints.joints) == 6 and len(field.externalJoints.joints) == 1
    values = list(field.joints.joints) + list(field.externalJoints.joints)
    assert all(math.isfinite(v) for v in values)
    return values


def peer(a):
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0))
            sock.settimeout(.0025)
            pos = [0.] * 7
            msg = pb.EgmRobot()
            msg.header.mtype = pb.EgmHeader.MSGTYPE_DATA
            msg.motorState.state = pb.EgmMotorState.MOTORS_ON
            msg.mciState.state = pb.EgmMCIState.MCI_RUNNING
            msg.rapidExecState.state = pb.EgmRapidCtrlExecState.RAPID_RUNNING
            target = ('127.0.0.1', ports[a])
            seq = 0
            while not stop.is_set():
                tick = time.monotonic()
                seq += 1
                msg.header.seqno = seq
                msg.feedBack.joints.joints[:] = pos[:6]
                msg.feedBack.externalJoints.joints[:] = pos[6:]
                sock.sendto(msg.SerializeToString(), target)
                try:
                    raw, addr = sock.recvfrom(8192)
                except socket.timeout:
                    pass
                else:
                    assert addr == target
                    out = pb.EgmSensor.FromString(raw)
                    assert out.header.mtype == pb.EgmHeader.MSGTYPE_CORRECTION
                    pos = unpack(out.planned)
                    vel = unpack(out.speedRef) if out.HasField('speedRef') else None
                    if vel is not None:
                        assert max(map(abs, vel)) <= 10.000001
                    samples[a].append((time.monotonic() - start, out.header.seqno, pos, vel))
                stop.wait(max(0, tick + .004032 - time.monotonic()))
    except BaseException as error:
        errors.append(error)
        stop.set()


def publish(target):
    for a, pub in enumerate(pubs):
        pub.publish(Float64MultiArray(data=[
            math.radians(target[7*a+j-1]) for j in chain]))


def wait_until(condition, seconds, label, step=None):
    end = time.monotonic() + seconds
    while True:
        if errors:
            raise errors[0]
        assert manager.poll() is None, 'controller_manager exited'
        if step:
            step()
        if condition():
            return
        if time.monotonic() > end:
            raise TimeoutError((label, [s[-1:] for s in samples]))
        rclpy.spin_once(node, timeout_sec=.008)


def phase(label, target, count=12):
    offsets = [len(s) for s in samples]
    expected = [min(10., max(-10., v)) for v in target]

    def settled():
        for a, stream in enumerate(samples):
            if len(stream) - offsets[a] < count:
                return False
            for _, _, _, vel in stream[-count:]:
                if vel is None or max(abs(vel[i] - expected[a*7+i]) for i in range(7)) > 1e-7:
                    return False
        return True

    wait_until(settled, 3, label, lambda: publish(target))
    for a, stream in enumerate(samples):
        last = stream[-count:]
        for j in range(7):
            delta = last[-1][2][j] - last[0][2][j]
            v = expected[7*a+j]
            if not v:
                assert abs(delta) < 1e-9, (label, a, j, delta)
            else:
                assert delta * v > 0, (label, a, j, delta)
                # A common step for all moving axes catches double integration and unit errors.
                elapsed = last[-1][0] - last[0][0]
                assert abs(delta / v - elapsed) < .012, (label, delta / v, elapsed)
    print('PASS', label, flush=True)


robot_description(False)
xml = robot_description(True)
rclpy.init()
node = rclpy.create_node('v1_offline_probe', namespace='/yumi')
description = node.create_publisher(String, 'robot_description', QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
controllers = [f'joint_group_vel_controller_{s}' for s in arms]
pubs = [node.create_publisher(Float64MultiArray, name + '/commands', 1) for name in controllers]
log = open('manager.log', 'w')
if launch_test:
    # Use the installed bringup and its controller-group activation with real defaults.
    assert Path(share('yumi_launch')).resolve().is_relative_to(root / 'install')
    manager = sp.Popen([
        'ros2', 'launch', 'yumi_launch', 'yumi_egm_bringup.launch.py',
        'robot_ip:=127.0.0.1', 'egm_velocity:=true', 'controllers:=' + ','.join(controllers),
        f'egm_left_port:={ports[0]}', f'egm_right_port:={ports[1]}', 'use_rviz:=false',
    ], start_new_session=True, stdout=log, stderr=sp.STDOUT)
else:
    manager = sp.Popen(['/opt/ros/jazzy/lib/controller_manager/ros2_control_node', '--ros-args',
                        '-r', '__ns:=/yumi', '-p', 'enforce_command_limits:=true', '-r', '~/robot_description:=/yumi/robot_description',
                        '--params-file', str(config / 'controllers.yaml'),
                        '--params-file', str(config / 'egm_controllers.yaml')],
                       stdout=log, stderr=sp.STDOUT)
threads = [threading.Thread(target=peer, args=(a,)) for a in range(2)]
try:
    # Both simulated peers share the GIL with the publisher. Collect before
    # the timed run, not while the growing trace pauses both synthetic arms.
    gc.collect()
    gc.disable()
    for th in threads:
        th.start()
    if launch_test:
        wait_until(lambda: all(s and s[-1][3] is not None for s in samples), 20, 'group handover')
    else:
        description.publish(String(data=xml))
        wait_until(lambda: all(len(s) >= 100 for s in samples), 12, 'initial feedback')
        assert all(r[3] is None for s in samples for r in s)
        # Confirm the process actually loaded this build, including its protocol library.
        maps = Path(f'/proc/{manager.pid}/maps').read_text()
        for library in ('yumi_egm_hw/lib/libyumi_egm_system.so', 'abb_libegm/lib/libabb_libegm.so'):
            assert str(root / 'install' / library) in maps, library
        sp.run(['/opt/ros/jazzy/lib/controller_manager/spawner', *controllers,
                '-c', '/yumi/controller_manager', '--activate-as-group',
                '--param-file', str(config / 'controllers.yaml')],
               stdout=log, stderr=sp.STDOUT, timeout=20, check=True)
    wait_until(lambda: all(pub.get_subscription_count() for pub in pubs), 5, 'discovery')
    phase('zero on activation', zero)
    if launch_test:
        phase('both arms via launch', [0.2] + [0.] * 12 + [-0.1])
        phase('final hold', zero, 35)
    elif endurance:
        # Use the actual defaults. Cross both the old travel and claim-time boundaries.
        target = [0.35] + [0.] * 13
        began = time.monotonic()
        wait_until(lambda: time.monotonic() - began >= 56, 59, 'continuous claim',
                   lambda: publish(target))
        phase('still moving after 54 seconds', target)
        phase('final hold', zero, 35)
        travel = samples[0][-1][2][0]
        assert 19 < travel < 21, travel
        print('PASS continuous claim', time.monotonic() - began, 's, J1', travel, 'deg', flush=True)
    else:
        vector = [(i+1) * .25 * (-1 if i % 2 else 1) for i in range(14)]
        phase('14 distinct velocities in ROS chain order', vector, 30)
        phase('reversal and signed degree conversion', [-x for x in vector], 30)
        phase('zero and hold', zero, 25)
        for i in range(14):
            cmd = zero.copy()
            cmd[i] = -1.5 if i >= 7 else 1.5
            phase(f'{arms[i//7]} J{i%7+1} only', cmd)
            phase('hold', zero)
        phase('speed clamp', [15.] + [0.]*12 + [-15.], 30)
        phase('final hold', zero, 35)
finally:
    if manager.poll() is None:
        manager.send_signal(signal.SIGINT)
        try:
            manager.wait(12 if launch_test else 5)
        except sp.TimeoutExpired:
            manager.kill()
            manager.wait()
    stop.set()
    for th in threads:
        th.join(1)
    gc.enable()
    log.close()
    node.destroy_node()
    rclpy.shutdown()
    with open('wire.csv', 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['elapsed_s', 'arm', 'seq'] + [
            f'J{i}_{unit}' for unit in ('deg', 'deg_s') for i in range(1, 8)])
        for a, s in enumerate(samples):
            for t, seq, q, v in s:
                writer.writerow([t, arms[a], seq, *q, *(v or ['']*7)])

# Analyse the trace only after both peers stop. Iterating the long live
# trace can starve Python's UDP threads and trigger a real feedback timeout.
manager_log = Path('manager.log').read_text()
assert 'EGM braking:' not in manager_log and 'EGM fault:' not in manager_log, 'EGM interlock triggered'
for s in samples:
    for prev, curr in zip(s, s[1:]):
        assert curr[1] == prev[1]+1, 'UDP sequence discontinuity'
        if curr[3] is not None and prev[3] is not None:
            for j in range(7):
                acceleration = 10 if endurance or launch_test else 40
                assert abs(curr[3][j] - prev[3][j]) <= .02 * acceleration + 1e-6
                # Trapezoid area during a constant acceleration ramp.
                dv = curr[3][j] - prev[3][j]
                if abs(dv) > 1e-8:
                    dq = curr[2][j] - prev[2][j]
                    assert abs(dq) + 1e-9 >= abs((curr[3][j]+prev[3][j])*dv / (2 * acceleration))
if errors:
    raise errors[0]
report = {'peak_deg_s': [max(abs(v) for r in s if r[3] for v in r[3]) for s in samples],
          'isolated_axes': 1 if endurance else (0 if launch_test else 14), 'result': 'PASS'}

report['frames'] = [len(s) for s in samples]
report['speed_frames'] = [sum(r[3] is not None for r in s) for s in samples]
assert manager.returncode == 0, manager.returncode
if launch_test:
    assert 'process has died' not in manager_log and 'EGM fault:' not in manager_log
    assert 'Activating controllers: [ ' + ' '.join(controllers) + ' ]' in manager_log
assert 'Enforcing command limits is disabled' not in manager_log
assert not errors, errors
Path('result.json').write_text(json.dumps(report, indent=2)+'\n')
print(report)
