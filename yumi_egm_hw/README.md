# YuMi ROS 2 EGM 位置控制

目标平台：ROS 2 Jazzy / Ubuntu 24.04，YuMi RobotWare 6.12.00.00 + 689-1。
本包新增 `yumi_egm_hw/YumiEgmSystem`，原 `yumi_hw/YumiRapidSystem` 和默认 TCP/mock 入口保持原行为。
当前实现仅关节位置引导；速度接口仅反馈，不支持速度命令、笛卡尔 EGM、RWS 自动启停或运行中切换 TCP/EGM。停机后可通过 Key 1 复位并从三个入口启动，在示教器上选择 RWS/TCP、EGM 或 Cancel。

## 构建

EGM 的协议类型来自固定版本 abb_libegm；本插件自己管理两个 UDP 通道，直接使用原始 Protobuf 报文，避免库七轴 wrapper 与旧 URDF 重复重排。
不使用 abb_libegm 自带轨迹插值：轨迹插值仍由 ROS 2 joint_trajectory_controller 完成。

```bash
sudo apt install libprotobuf-dev protobuf-compiler libboost-regex-dev libboost-system-dev libboost-thread-dev
cd ~/ros2_ws/src/yumi
# 本次已准备了该依赖 checkout；新环境才需要执行：
mkdir -p dependencies/egm
vcs import dependencies/egm < dependencies/yumi_egm.repos
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/yumi --packages-up-to yumi_egm_hw yumi_launch
source install/setup.bash
```

`yumi_launch` 没有强制依赖 EGM 包，因此仅构建原 TCP 功能仍可只选择 `--packages-up-to yumi_launch`。
`dependencies/egm` 是忽略提交的外部 checkout，版本由 `.repos` 固定。

## 离线准备控制器文件

[RobotStudio 导入说明](controller/ROBOTSTUDIO_INSTALL.md) 列出了任务、地址和校验顺序。
生成器先以 exclusive 模式创建 ZIP、验证 CRC 和所有文件 SHA256，再创建副本；目标目录或 ZIP 已存在会拒绝覆盖。
它仅写本地文件，不连接控制器。

```bash
python3 ~/ros2_ws/src/yumi/yumi_egm_hw/scripts/prepare_controller.py \
  --source ~/ros2_ws/src/yumi-6.12rws_20260706-test \
  --destination ~/ros2_ws/src/yumi-6.12dual_20261218 \
  --pc-ip 192.168.125.202
```

生成器核对 2026-07-06 备份中三个任务模块的 SHA256 后才合并旧 TCP 代码。其他修订需先审查。重新生成时请使用新的目标名。
将新目录中的 `EGM_INSTALL` 复制到 Windows 笔记本；在匹配 RW6.12 的虚拟控制器中先检查，再由操作员向真机增量导入。
不需要在 Windows 安装 ROS。EGM Remote Address 指向 Ubuntu，不指向笔记本。

## 用不同 launch 选择 TCP 或 EGM

示教器选 `RWS/TCP` 时，ROS 1 Noetic `bimanual_rws` 默认位置控制与当前 ROS 2 默认硬件 `yumi_hw/YumiRapidSystem` 均使用 RAPID TCP（双臂端口 11002）。这两条路径仍需在目标控制器实测。
`wrap_the_bear` 的现有 `velcro_motion.launch.py`、`demo_launch.py` 和业务代码保持原样，继续使用这条 TCP 链路。

| 用途 | launch | 默认行为 |
|---|---|---|
| 原 TCP + MoveIt | `ros2 launch yumi_launch yumi_moveit_bringup.launch.py` | 原 500 Hz 配置，双臂位置轨迹，启动夹爪 |
| EGM 反馈与会话调试 | `ros2 launch yumi_launch yumi_egm_bringup.launch.py` | 250 Hz，只加载状态广播器，关闭夹爪 |
| EGM 位置轨迹 + MoveIt | `ros2 launch yumi_launch yumi_egm_moveit_bringup.launch.py` | 250 Hz，双臂位置轨迹，允许 partial goal，关闭夹爪 |

两个运动后端使用相同的 `/yumi/joint_states`、`/joint_states`、
`/yumi/joint_traj_pos_controller_both/joint_trajectory` 和
`/yumi/joint_traj_pos_controller_both/follow_joint_trajectory`；MoveIt 继续提供 `/move_action`。
因此上层关节轨迹接口无需因 TCP/EGM 改名；EGM 仍仅支持位置命令。

**先按[导入与切换说明](controller/ROBOTSTUDIO_INSTALL.md)在虚拟控制器检查。** 三个模块配套使用。控制器确认停机、旧 ROS 退出后，用已有 Key 1 复位，核实双臂和 `ROS_StateServer` 均从入口启动。状态服务器只弹一次菜单。TCP 选定后再连客户端，EGM 先启动接收端再点选。菜单 60 秒超时，Cancel 不启动双臂。两个硬件 bringup 互斥。

夹爪任务独立于菜单。全局复位后再启动夹爪会开合、标定，请勿夹持工件这样操作。首次验收仅启用三个双模式任务，ROS 2 TCP 需显式关闭默认的夹爪节点。

EGM + MoveIt 入口用于独立调试，不启动 `wrap_the_bear` 的相机、TRAC-IK service 或 readiness 节点。
完整 `wrap_the_bear` 还依赖夹爪；EGM 与夹爪任务共存尚未验收，不能把共享 action 接口视为完整任务已经验证。
也不要只给 `wrap_the_bear` 原 launch 更换 `hardware_plugin` 来代替 EGM 入口：它没有显式选择 EGM 的专用控制器配置和关闭夹爪。

## 联调入口（机器人端尚未校验前不要执行实机运动）

示教器菜单出现后，先启动以下 ROS 入口，待接收端就绪后选择 EGM。ROS 默认等待最多 30 秒接收两臂 RUNNING 反馈。
超时后重启 bringup；单臂上线不会激活整个硬件。

```bash
ros2 launch yumi_launch yumi_egm_bringup.launch.py
```

默认仅启动 joint_state_broadcaster、状态聚合和 RViz，夹爪关闭。
但位置引导会话仍回复当前位置参考值，不是被动监听；机器人端有一条建立 fine point 的当前位置 MoveAbsJ。
默认 UDP 端口左 6510、右 6511，机器人 IP 192.168.125.1；可用 `robot_ip`、`egm_left_port`、`egm_right_port` launch 参数更改。
自定义端口时必须同步更新 RobotStudio 配置。

```bash
ros2 control list_hardware_interfaces -c /yumi/controller_manager
ros2 topic echo /joint_states --once
```

两臂反馈映射核实后，才加载现有位置轨迹控制器：

```bash
ros2 run controller_manager spawner joint_traj_pos_controller_both \
  --controller-manager /yumi/controller_manager
```

也可在 EGM bringup 中显式使用 `controllers:=joint_traj_pos_controller_both`。
现有 `/yumi/joint_traj_pos_controller_both/follow_joint_trajectory` action 保持不变。
EGM 专用配置覆盖 update_rate=250 和 allow_partial_joints_goal=true，原 TCP 配置不修改。

MoveIt 可另开终端启动，不要再启动第二个硬件 bringup：

```bash
ros2 launch yumi_moveit_config yumi_moveit.launch.py \
  hardware_plugin:=yumi_egm_hw/YumiEgmSystem
```

确认反馈后，也可停止已有 bringup，改用一体入口（会直接加载位置轨迹控制器）：

```bash
ros2 launch yumi_launch yumi_egm_moveit_bringup.launch.py
```

一体入口将 `robot_ip`、`egm_left_port`、`egm_right_port` 同时传给硬件与 MoveIt 的机器人描述；`use_rviz:=false` 可关闭显示。

首次只用小角度、低速轨迹验证。不要直接照搬原手册中忽略容差的 45 度测试作为 EGM 首测。

## 通信、生命周期和限制

- 机器人发起两条 UDP 会话，电脑只接受配置 robot_ip 的报文，并回复该报文来源端口。
- `on_configure` 绑定 UDP 端口并启动线程，`on_activate` 等待两臂新鲜且 RUNNING 的反馈；目标从实测位置初始化。
- 原始 wire `[r1,r2,r3,r4,r5,r6,external0]` → ROS joint_1..7 为 `[0,1,3,4,5,6,2]`，左右分别处理。按名称导出 ROS 接口。
- 仅接受六个 robot joints 和至少一个 external joint，校验有限值；重复/过期序号和畸形报文不刷新反馈时间。
- 未加载控制器或停用后发送当前反馈位置；运动时按最新控制目标输出，未占用的关节使用反馈位置。
- EGM 目标变化限制为 10 deg/s 与 URDF velocity limit 中较低者；命令位置越界或 NaN 触发故障。这是目标变化限速，不是实机速度保证。
- 硬件参数：`activation_timeout_ms=30000`、`feedback_timeout_ms=100`、`command_timeout_ms=100`、`max_speed_deg_s=10`。这些参数可在 xacro 的 EGM hardware 标签中配置。
- 反馈使用 steady clock 的接收间隔估算速度；两个通道不是严格同步采样，没有实现 MultiMove 同步保证。
- 双臂任一反馈超时、状态退出 RUNNING、会话序号重置或 ROS 写入超时会锁存故障，停止两条通道回复。两臂的控制器通信超时响应必须实机验收。
- `read`/`write` 不等待网络反馈，通信线程使用短 poll；它不是硬实时性能保证。
- 不自动恢复会话或重放旧目标；故障后先确认机器人停止，停止任务和 ROS，排查并重新建立会话。
- action 取消由轨迹控制器处理；停止、取消、断网的实际物理响应尚待实机验证。

## 验证

```bash
colcon test --packages-select yumi_egm_hw yumi_hw yumi_rapid_protocol
colcon test-result --verbose
```

EGM 测试仅向 127.0.0.1 发送报文：插件加载、配置拒绝、14 轴映射与当前位置输出、仅单臂/非运行状态拒绝激活、命令 wire 映射与限速、反馈超时、命令超时、坏包/重复包、会话重置和 NaN。
电脑端离线测试与 RobotStudio RAPID 编译、实机验收分别记录；当前没有部署或执行任何机器人端脚本。

可选的完整 launch/action 本机模拟测试（先构建并 source 工作区）：

```bash
sudo apt install python3-protobuf
cd ~/ros2_ws/src/yumi
protoc -I dependencies/egm/abb_libegm/proto --python_out=/tmp dependencies/egm/abb_libegm/proto/egm.proto
ROS_DOMAIN_ID=94 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  ROS_HOME=/tmp/yumi-egm-test-home ROS_LOG_DIR=/tmp/yumi-egm-test-log \
  PYTHONPATH=/tmp:$PYTHONPATH python3 yumi_egm_hw/test/test_launch_udp.py
```

此测试启动独立的 EGM launch，目标强制为 127.0.0.1；需本机 6510/6511 空闲。它会执行模拟右腕 1° partial goal，并核对 250 Hz 配置和 partial goal 参数。日志位于 `/tmp/yumi-egm-e2e.log`。
