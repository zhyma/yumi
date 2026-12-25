#!/usr/bin/env python3
# Optional loopback launch/action integration test; see README for isolated ROS settings.
import os, signal, subprocess, threading, time, socket, math
import egm_pb2 as pb
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rcl_interfaces.srv import GetParameters
from controller_manager_msgs.srv import ListControllers

if (not __debug__ or {name for _, name in socket.if_nameindex()} != {'lo'} or
        os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
    raise RuntimeError('Run only in a private loopback network with LOCALHOST discovery')

# Check outgoing protobuf fields independently of the driver and simulated feedback.
samples = [[], []]
stop = threading.Event()
def robot(arm):
    channel=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    channel.settimeout(0.001)
    joints=[0.0]*6; external=0.0; seq=1
    while not stop.is_set():
        start=time.monotonic()
        msg=pb.EgmRobot()
        msg.header.seqno=seq; msg.header.tm=int(time.monotonic()*1000)&0xffffffff
        msg.header.mtype=pb.EgmHeader.MSGTYPE_DATA
        seq+=1
        msg.feedBack.joints.joints.extend(joints)
        msg.feedBack.externalJoints.joints.append(external)
        msg.motorState.state=pb.EgmMotorState.MOTORS_ON
        msg.mciState.state=pb.EgmMCIState.MCI_RUNNING
        msg.rapidExecState.state=pb.EgmRapidCtrlExecState.RAPID_RUNNING
        channel.sendto(msg.SerializeToString(),('127.0.0.1',6510+arm))
        try:
            data,_=channel.recvfrom(8192)
            reply=pb.EgmSensor();reply.ParseFromString(data)
            joints=list(reply.planned.joints.joints)
            external=reply.planned.externalJoints.joints[0]
            samples[arm].append((*joints, external))
        except socket.timeout:
            pass
        stop.wait(max(0,0.004-(time.monotonic()-start)))
    channel.close()

log=open('/tmp/yumi-egm-e2e.log','w')
launch=subprocess.Popen(['ros2','launch','yumi_launch','yumi_egm_bringup.launch.py',
    'robot_ip:=127.0.0.1','controllers:=joint_traj_pos_controller_both','use_rviz:=false'],
    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
threads=[threading.Thread(target=robot,args=(a,)) for a in range(2)]
for t in threads:t.start()
node=None
try:
    rclpy.init();node=rclpy.create_node('egm_e2e_test')
    pub = node.create_publisher(
        JointTrajectory, '/yumi/joint_traj_pos_controller_both/joint_trajectory', 1)
    client=ActionClient(node,FollowJointTrajectory,'/yumi/joint_traj_pos_controller_both/follow_joint_trajectory')
    assert client.wait_for_server(timeout_sec=20),'action server did not start'
    service=node.create_client(ListControllers,'/yumi/controller_manager/list_controllers')
    assert service.wait_for_service(timeout_sec=10)
    deadline=time.monotonic()+10
    while True:
        future=service.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=2)
        if future.result() and any(c.name=='joint_traj_pos_controller_both' and c.state=='active' for c in future.result().controller):
            break
        assert time.monotonic()<deadline,'JTC never became active'
        time.sleep(0.05)
    goal=FollowJointTrajectory.Goal()
    goal.trajectory.joint_names=['yumi_joint_6_r']
    p=JointTrajectoryPoint();p.positions=[math.radians(1)];p.time_from_start.sec=2
    goal.trajectory.points=[p]
    future=client.send_goal_async(goal);rclpy.spin_until_future_complete(node,future,timeout_sec=5)
    handle=future.result();assert handle and handle.accepted,'partial goal rejected'
    result=handle.get_result_async();rclpy.spin_until_future_complete(node,result,timeout_sec=8)
    assert result.result(), 'result timeout'
    assert result.result().result.error_code==0,result.result().result
    # The action result can precede the last EGM reply. Require ten fresh,
    # consecutive samples at the target before checking all other fields.
    def wait_for_wire_target(arm, index, target, timeout):
        first = len(samples[arm])
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert all(t.is_alive() for t in threads)
            latest = samples[arm][-10:]
            if len(samples[arm]) >= first + 10 and all(
                    abs(row[index] - target) < 1e-6 for row in latest):
                return
            rclpy.spin_once(node, timeout_sec=0.01)
        raise AssertionError((arm, index, target, samples[arm][-1:]))

    wait_for_wire_target(1, 5, 1.0, 1.0)
    for arm, rows in enumerate(samples):
        assert len(rows) > 100
        for i in range(7):
            values = [row[i] for row in rows]
            if arm == 1 and i == 5:
                assert abs(values[-1] - 1.0) < 1e-6, values[-1]
            else:
                assert max(map(abs, values)) < 1e-6, (arm, i)
    print('PASS partial action: right J6 changed only right joints[5]')

    # Match wrap_the_bear's full command layout. Keep the wrist at its new angle
    # and change only left J7 via the independent trajectory topic.
    deadline = time.monotonic() + 5
    while not pub.get_subscription_count():
        assert time.monotonic() < deadline, 'no trajectory subscriber'
        rclpy.spin_once(node, timeout_sec=0.02)
    trajectory = JointTrajectory()
    trajectory.joint_names = [
        f'yumi_joint_{j}_{side}' for side in 'lr' for j in (1, 2, 7, 3, 4, 5, 6)]
    point = JointTrajectoryPoint()
    point.positions = [math.radians(x) for x in (
        0, 0, -0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1)]
    point.time_from_start.sec = 1
    trajectory.points = [point]
    start = [len(rows) for rows in samples]
    pub.publish(trajectory)
    wait_for_wire_target(0, 6, -0.5, 2.0)
    for arm, rows in enumerate(samples):
        data = rows[start[arm]:]
        assert len(data) > 100
        print("Topic final raw fields", arm, data[-1])
        for i in range(7):
            if arm == 0 and i == 6:
                assert abs(data[-1][i] + 0.5) < 1e-6, (min(r[i] for r in data), max(r[i] for r in data))
            else:
                expected = 1.0 if arm == 1 and i == 5 else 0.0
                assert all(abs(row[i] - expected) < 1e-6 for row in data), (arm, i)
    print('PASS 14-joint topic: left J7 changed only left externalJoints[0]')
    for target,key,expected in [('/yumi/controller_manager','update_rate','250'),
        ('/yumi/joint_traj_pos_controller_both','allow_partial_joints_goal','True')]:
        service=node.create_client(GetParameters,target+'/get_parameters')
        assert service.wait_for_service(timeout_sec=5), target
        request=GetParameters.Request();request.names=[key]
        future=service.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=5)
        assert future.result(),target
        value=future.result().values[0]
        actual=str(value.bool_value) if expected=='True' else str(value.integer_value)
        assert actual==expected,(target,key,actual)
        print(target,key,actual)
finally:
    if launch.poll() is None:
        os.killpg(launch.pid,signal.SIGINT)
        try:launch.wait(timeout=8)
        except subprocess.TimeoutExpired:os.killpg(launch.pid,signal.SIGKILL);launch.wait()
    stop.set()
    for t in threads:t.join()
    if node:node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
    log.close()
