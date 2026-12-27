"""One capture only. No network probes, no ROS graph discovery or retry."""
import os,sys,subprocess as sp,time,re
from pathlib import Path
from datetime import datetime
D=Path.cwd()
W=D.parent
def now():return datetime.now().astimezone().isoformat(timespec='milliseconds')
def check(v,m):
    if not v:raise SystemExit('BLOCKED: '+m)
def command(*cmd):return sp.check_output(cmd,text=True,timeout=2).strip()
def empty():
    return (D/'egm.pcap').stat().st_size==24 and len((D/'frames.csv').read_bytes().splitlines())==1 and not (D/'summary.json').exists()
def free():
    return not command('ss','-Huan','( sport = :6510 or sport = :6511 or dport = :6510 or dport = :6511 or ( sport >= :28900 and sport < :29150 ) )')
def precheck():
    check(not (D/'used').exists(),'already used')
    check(D.parent.name=="round2-050" and D.name.startswith('session-'),'session')
    check('dev enp0s31f6 src 192.168.125.202' in command('ip','-4','route','get','192.168.125.1'),'route')
    check(Path('/sys/class/net/enp0s31f6/carrier').read_text().strip()=='1','link')
    rec=int((D/'recorder.pid').read_text())
    check(Path('/proc',str(rec),'comm').read_text().strip()=='python3' and str(D/'recorder.py').encode() in Path('/proc',str(rec),'cmdline').read_bytes(),'not the active recorder')
    matching=[]
    for file in Path('/proc').glob('[0-9]*/comm'):
        try:
            if file.read_text().strip()!='tcpdump':continue
            cap=file.parent
            args=(cap/'cmdline').read_bytes().rstrip(bytes([0])).decode().split(chr(0))
            if args!=['/usr/bin/tcpdump','--immediate-mode','-i','enp0s31f6','-p','-nn','-s','1600','-U','-c','180000','-w','-','udp and ((src host 192.168.125.1 and dst host 192.168.125.202 and (dst port 6510 or dst port 6511)) or (src host 192.168.125.202 and dst host 192.168.125.1 and (src port 6510 or src port 6511)))']: continue
            ppid=int(re.search(r'PPid:\s*(\d+)',(cap/'status').read_text())[1])
            timeout=Path('/proc',str(ppid))
            if (timeout/'comm').read_text().strip()=='timeout' and (timeout/'cmdline').read_bytes().split(bytes([0]))[1:3]==[b'--signal=INT',b'900']: matching.append(ppid)
        except (OSError,AttributeError):pass
    check(len(matching)==1,'missing or ambiguous filtered tcpdump')
    left=900-int(command('ps','-o','etimes=','-p',str(matching[0])))
    check(left>240,'less than four minutes of capture left')
    check(empty(),'capture not empty or ended')
    check(not command('ss','-Htan','state','established','dst','192.168.125.1'),'TCP connection to robot')
    for p in Path('/proc').glob('[0-9]*'):
        if int(p.name) in [os.getpid(),os.getppid()]:continue
        try:
            args=(p/'cmdline').read_bytes().decode(errors='ignore').replace(chr(0),' ').strip()
            if not args:continue
            if re.search(r'(?:^|[ /])(ros2_control_node|ros2|rviz2|move_group|roslaunch|roscore|rosbag|robot_state_publisher|joint_state_publisher|yumi_gripper_node)(?: |$)|follow_joint_trajectory|joint_trajectory_controller|wrap_the_bear',args,re.I) and '<<' not in args:
                raise SystemExit('BLOCKED: check process '+p.name+' '+(p/'comm').read_text().strip())
            maps=(p/'maps').read_text()
            if re.search(r'/(librclcpp|librcl|librmw_\w+|libddsc|libfastrtps|libyumi_\w+)\.so',maps):
                raise SystemExit('BLOCKED: ROS/DDS process '+p.name)
        except (OSError,AttributeError):pass
    check(free() and empty(),'ports/domain or existing data')
    print(now(),'Preflight OK | empty capture | UDP free | no local ROS detected | capture remaining ~',left,'s')
