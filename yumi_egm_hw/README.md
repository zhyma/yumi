# YuMi ROS 2 EGM 关节控制

> **双臂速度指令保护**　[专用速度控制器与离线测试](../yumi_velocity_controller/README.md) 提供 100 ms 指令超时和人工复位。旧的左右速度转发入口不含这层保护。

**验证范围**　历史 T1–T7 实机实验使用独立程序，记录保存在 `bimanual_ros2_egm_velocity` 分支的 `experiments/egm_velocity/`。合并后的插件已通过隔离回环检查，尚未实机验收。下方旧版位置控制的现场记录仅供对照。

## 选择控制模式

两个模式都使用 `yumi_egm_hw/YumiEgmSystem`。下表列出 `yumi_egm_bringup.launch.py` 的参数组合。默认 `controllers:=none` 只启动状态广播器，插件仍回送关节位置。EGM 专用入口不启动夹爪。

| 用途 | `egm_velocity` | `controllers` | EGM 回包 |
|---|---|---|---|
| 双臂位置轨迹 | `false`（默认） | `joint_traj_pos_controller_both` | `planned` |
| 双臂速度前馈 | `true` | `joint_group_vel_controller_l,joint_group_vel_controller_r` | 接管后发送 `planned` 和 `speedRef` |

位置模式继续使用原有 FollowJointTrajectory action 和 JointTrajectory topic。MoveIt 一体入口固定加载位置轨迹控制器。单独开启速度接口不会把位置轨迹转换成速度指令，会改变插件采用的超时默认值。

速度模式下，启动脚本启用 controller_manager 的 URDF 命令限位，左右速度控制器在同一次切换中激活。接管前必须满足下方稳定反馈条件，启动后需核实两个控制器均为 active。每臂在 `/yumi/joint_group_vel_controller_l/commands` 或 `/yumi/joint_group_vel_controller_r/commands` 接收 `std_msgs/msg/Float64MultiArray`，单位 rad/s，顺序为 J1、J2、J7、J3、J4、J5、J6。驱动按反馈间隔积分产生位置参考，并把施加的速度转换为 deg/s 写入 `speedRef`。

**上层接入要求**　速度控制器可能保持最后的命令。上层应监测指令来源的时效，确保异常时不持续转发旧速度。结束运动前先发零速并核对参考和实际反馈，再完整释放速度控制器。停止发布消息本身不能保证速度归零。

## 两种模式共用的关节限速

位置控制和速度前馈共用一个软件限速，默认 **10°/s**。要永久调整两种模式的默认值，只修改 [yumi_egm_system.hpp](include/yumi_egm_hw/yumi_egm_system.hpp) 中的 `kDefaultMaxSpeedDegS`，重新编译 `yumi_egm_hw` 并重启驱动。若需要覆盖默认值，在 `yumi.ros2_control.xacro` 的 EGM 专用 hardware 参数区设置一次 `max_speed_deg_s`，两个模式都会读取该值。参数必须是有限正数，单位为度每秒。

位置模式限制每个反馈周期的位置参考增量。速度模式在请求超过软件限速时锁定减速请求。两种模式的输出还受逐轴 URDF 速度上限约束。该参数不改变加减速度、跟随误差阈值或 RAPID 配置。

## 插件配置与行为

- 默认只声明位置命令。Xacro 与 launch 参数 `egm_velocity` 显式开启后额外声明速度命令，替代历史 V1 的 `offline_velocity`。开关决定可用接口及对应的默认参数，不自动启动速度控制器。位置与速度控制器不能同时占用手臂。切换速度控制权前应先平稳归零、完整释放，再重新接管。正常释放后可以再次接管。
- `egm_local_ip` 默认为 `127.0.0.1`。本机与 `robot_ip` 必须同为回环或同为非回环，非回环两端必须不同。默认机器人地址是非回环，未显式配置本机网卡时拒绝初始化。左右 UDP 端口默认 6510 和 6511。插件检查报文来源 IP 和会话来源端口。
- 关节位置和速度限位来自 ROS 2 硬件信息。缺少任一轴的有效限位时初始化失败。接管时用实测角初始化参考。速度模式按有效反馈的时间步积分，单步最多 20 ms，发送位置参考与速度前馈。未分配速度接口的轴使用零速参考。
- 速度接口开启时，默认 `feedback_timeout_ms=35`、`command_timeout_ms=40`。只声明位置时两项均为 100 ms。两种配置默认 `activation_timeout_ms=30000`。
- 速度接管前，两臂须有连续稳定反馈。默认 `handover_ms=300`，各轴峰峰值小于 `handover_range_deg=0.03`，与稳定窗口起点的偏差小于 `handover_error_deg=0.05`。间隔过长、跳号或波动超限会重新计时。该窗口与实验的预设起点、1000 组静止采样及固定/回送流程无关。
- 速度模式默认 `max_acceleration_deg_s2=10`。跟随偏差超过 `brake_error_deg=0.28`、反馈跳号、间隔超过 `feedback_gap_ms=20`、写入过期或请求超过配置速度时，锁定减速请求。偏差超过 `fault_error_deg=0.45`、反馈过期、退出运行、位置越界等会锁定故障并停止双方回包。两类异常都需排查并重新建立会话。不能把软件请求视为已停稳。
- 写入超时只覆盖控制器到硬件的 write 调用。上层持续重写旧目标时，插件无法从写入间隔识别旧目标。外部速度流仍需独立的命令时效检查。
- 固定运动时间、实验相对角度、轨迹窗口、回位精度、报告阈值和现场监督脚本均留在实验目录。正式插件没有固定时长或一次接管限制。测试脚本 `test/v1_loop.py` 的 V1 模型和快速斜率只在隔离回环中使用。设置 `EGM_ENDURANCE=1` 可让此脚本使用默认速度参数验证超过 54 s 及 12.5° 的连续运动。

## 原位置控制部署记录

目标平台：ROS 2 Jazzy / Ubuntu 24.04，YuMi RobotWare 6.12.00.00 + 689-1。
本包新增 `yumi_egm_hw/YumiEgmSystem`，原 `yumi_hw/YumiRapidSystem` 和默认 TCP/mock 入口保持原行为。
原位置版仅关节位置引导；速度接口仅反馈，不支持速度命令、笛卡尔 EGM、RWS 自动启停或运行中切换 TCP/EGM。停机后可通过 Key 1 复位并从三个入口启动，在示教器上选择 RWS/TCP、EGM 或 Cancel。

## 构建

日常开发使用 `~/ros2_ws/src/yumi` 的 `bimanual_ros2_egm` 分支。与 `~/ros2_ws/src/wrap_the_bear` 的 `velcro_ros2_egm` 分支联合编译时，请使用该项目 `readme.md` 中的联合编译命令，两者共用 `~/ros2_ws/install`。下方命令用于单独构建驱动。

EGM 的协议类型来自固定版本 abb_libegm；本插件自己管理两个 UDP 通道，直接使用原始 Protobuf 报文，避免库七轴 wrapper 与旧 URDF 重复重排。
不使用 abb_libegm 自带轨迹插值：轨迹插值仍由 ROS 2 joint_trajectory_controller 完成。

```bash
sudo apt install libprotobuf-dev protobuf-compiler libboost-regex-dev libboost-system-dev libboost-thread-dev
cd ~/ros2_ws/src/yumi
# 仅在工作区尚未提供锁定版本的 abb_libegm 时导入依赖。
mkdir -p dependencies/egm
vcs import dependencies/egm < dependencies/yumi_egm.repos
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/yumi --packages-up-to yumi_egm_hw yumi_launch --cmake-clean-cache
source install/setup.bash
```

`yumi_launch` 没有强制依赖 EGM 包，因此仅构建原 TCP 功能仍可只选择 `--packages-up-to yumi_launch`。
`dependencies/egm` 是忽略提交的外部 checkout，版本由 `.repos` 固定。

## 当前实机部署版

[controller/deployed/](controller/deployed/) 保存了实机使用的三份 RAPID 模块和 SIO 增量配置。任务、两组地址预设和首次启动流程见 [RobotStudio 说明](controller/ROBOTSTUDIO_INSTALL.md#deployed)。
实机已验证 TCP 通信、EGM 首次激活及双腕 J6 同步各 +30° 后回位。完全断电再上电后的首次激活尚未验证。Ubuntu 驱动尚未集成 Windows 端测试的断线恢复改动。

## 旧版模板的离线生成

以下 `prepare_controller.py` 仅生成旧版模板产物，不生成或更新 `controller/deployed/`。请勿混用两个版本的模块和配置。
生成器先以 exclusive 模式创建 ZIP、验证 CRC 和所有文件 SHA256，再创建副本；目标目录或 ZIP 已存在会拒绝覆盖。
它仅写本地文件，不连接控制器。

```bash
python3 ~/ros2_ws/src/yumi/yumi_egm_hw/scripts/prepare_controller.py \
  --source ~/ros2_ws/src/yumi-6.12rws_20260706-test \
  --destination ~/ros2_ws/src/yumi-6.12dual_20261218 \
  --pc-ip 192.168.125.202
```

生成器核对 2026-07-06 备份中三个任务模块的 SHA256 后才合并旧 TCP 代码。其他修订需先审查。重新生成时请使用新的目标名。
旧版产物位于新目录的 `EGM_INSTALL`，可在匹配 RW 6.12 的虚拟控制器中单独检查。
不需要在 Windows 安装 ROS。EGM Remote Address 指向 Ubuntu，不指向笔记本。

## 用不同 launch 选择 TCP 或 EGM

示教器选 `RWS/TCP` 时，ROS 1 Noetic `bimanual_rws` 默认位置控制与当前 ROS 2 默认硬件 `yumi_hw/YumiRapidSystem` 均使用 RAPID TCP（双臂端口 11002）。TCP 通道已实测，上层客户端需要分别验收。
`wrap_the_bear` 的 `velcro_ros2_egm` 分支中，`velcro_motion.launch.py` 和 `demo_launch.py` 默认使用 TCP。`velcro_motion_egm.launch.py` 和 `demo_egm.launch.py` 选择双臂 EGM 位置控制，夹爪仍使用 TCP。

| 用途 | launch | 默认行为 |
|---|---|---|
| 原 TCP + MoveIt | `ros2 launch yumi_launch yumi_moveit_bringup.launch.py` | 原 500 Hz 配置，双臂位置轨迹，启动夹爪 |
| EGM 反馈与会话调试 | `ros2 launch yumi_launch yumi_egm_bringup.launch.py` | 250 Hz，只加载状态广播器，关闭夹爪 |
| EGM 位置轨迹 + MoveIt | `ros2 launch yumi_launch yumi_egm_moveit_bringup.launch.py` | 250 Hz，双臂位置轨迹，允许 partial goal，关闭夹爪 |

两个运动后端使用相同的 `/yumi/joint_states`、`/joint_states`、
`/yumi/joint_traj_pos_controller_both/joint_trajectory` 和
`/yumi/joint_traj_pos_controller_both/follow_joint_trajectory`；MoveIt 继续提供 `/move_action`。
以上轨迹接口适用于两个后端的位置控制器。速度前馈使用本页开头列出的独立速度指令接口。

**先按[导入与切换说明](controller/ROBOTSTUDIO_INSTALL.md)在虚拟控制器检查。** 三个模块配套使用。控制器确认停机、旧 ROS 退出后，用已有 Key 1 复位，核实双臂和 `ROS_StateServer` 均从入口启动。状态服务器负责菜单。TCP 选定后再连客户端。部署版 EGM 需要连续运行模式，Ubuntu 接收端就绪后选择 `EGM → 202 → OK → Confirm`。两个硬件 bringup 互斥。

夹爪任务独立于菜单。全局复位后再启动夹爪会开合、标定，请勿夹持工件这样操作。首次验收仅启用三个双模式任务，ROS 2 TCP 需显式关闭默认的夹爪节点。

EGM + MoveIt 入口用于独立调试，不启动 `wrap_the_bear` 的相机、TRAC-IK service 或 readiness 节点。
完整 `wrap_the_bear` 还依赖夹爪；EGM 与夹爪任务共存尚未验收，不能把共享 action 接口视为完整任务已经验证。
也不要只给 `wrap_the_bear` 原 launch 更换 `hardware_plugin` 来代替 EGM 入口：它没有显式选择 EGM 的专用控制器配置和关闭夹爪。

## 位置模式联调入口（机器人端尚未校验前不要执行实机运动）

以下示例要求 `EGM_LOCAL_IP` 为已核对的本地网卡地址，与控制器配置的目标一致。默认机器人 IP 为 `192.168.125.1`。隔离回环测试须将两端地址都设为 `127.0.0.1`。

示教器菜单出现后，先启动以下 ROS 入口，待接收端就绪后选择 EGM。ROS 默认等待最多 30 秒接收两臂 RUNNING 反馈。
超时后重启 bringup；单臂上线不会激活整个硬件。

```bash
ros2 launch yumi_launch yumi_egm_bringup.launch.py egm_local_ip:="${EGM_LOCAL_IP:?}"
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
  hardware_plugin:=yumi_egm_hw/YumiEgmSystem egm_local_ip:="${EGM_LOCAL_IP:?}"
```

确认反馈后，也可停止已有 bringup，改用一体入口（会直接加载位置轨迹控制器）：

```bash
ros2 launch yumi_launch yumi_egm_moveit_bringup.launch.py egm_local_ip:="${EGM_LOCAL_IP:?}"
```

一体入口将 `robot_ip`、`egm_local_ip`、`egm_velocity`、`egm_left_port`、`egm_right_port` 同时传给硬件与 MoveIt 的机器人描述；`use_rviz:=false` 可关闭显示。

首次只用小角度、低速轨迹验证。不要直接照搬原手册中忽略容差的 45 度测试作为 EGM 首测。

## 通信、生命周期和限制

- 机器人发起两条 UDP 会话，电脑只接受配置 robot_ip 的报文，并回复该报文来源端口。
- `on_configure` 绑定 UDP 端口并启动线程，`on_activate` 等待两臂新鲜且 RUNNING 的反馈；目标从实测位置初始化。
- 每臂原始 EGM 的 `joints[0..5]` 对应 `joint_1..6`，`externalJoints[0]` 对应 `joint_7`。插件按数字轴号存储，读写直接对应原始字段。ROS 接口用 rad，EGM 用度。
- 双臂位置控制器按关节名选取左右臂各自的 `1,2,7,3,4,5,6`。从原始字段提取这一顺序的索引是 `[0,1,6,2,3,4,5]`。插件直接处理 protobuf，不能再套用 abb_libegm 包装层的 Seven 重排。
- 纯静止回送不能证明轴号正确。运动前按轴号核对示教器与 ROS，尤其是 6 轴腕部和 7 轴。旧版的逐轴统计应从原始抓包重新解码。
- 仅接受六个 robot joints 和至少一个 external joint，校验有限值；重复/过期序号和畸形报文不刷新反馈时间。
- 未加载控制器或停用后发送当前反馈位置。位置模式下未占用的关节使用反馈位置，速度模式下未占用的关节保持零速参考。
- 位置命令越界或 NaN 触发故障。参考变化限速不能保证实机运动速度。
- 反馈使用 steady clock 的接收间隔估算速度；两个通道不是严格同步采样，没有实现 MultiMove 同步保证。
- 双臂任一反馈超时、状态退出 RUNNING、会话序号重置或位置模式下 ROS 写入超时会锁存故障，停止两条通道回复。两臂的控制器通信超时响应必须实机验收。
- `read`/`write` 不等待网络反馈，通信线程使用短 poll；它不是硬实时性能保证。
- Ubuntu 驱动锁存故障后不会自动恢复会话或重放旧目标，部署版 RAPID 可独立重建 UDP 会话。故障后先确认机器人停止，停止任务和 ROS，排查并重新建立会话。
- action 取消由轨迹控制器处理；停止、取消、断网的实际物理响应尚待实机验证。

## 验证

```bash
colcon test --packages-select yumi_egm_hw yumi_hw yumi_rapid_protocol
colcon test-result --verbose
```

EGM 测试仅向 127.0.0.1 发送报文：插件加载、配置拒绝、14 轴映射与当前位置输出、仅单臂/非运行状态拒绝激活、命令 wire 映射与限速、反馈超时、命令超时、坏包/重复包、会话重置和 NaN。
生成器测试覆盖旧版模板。离线测试不执行部署版 RAPID。

可选的 launch 集成测试要求专用的回环网络和 `LOCALHOST` 发现范围。先在独立工作区构建，并使用与 abb_libegm 匹配的 `egm_pb2.py`。以下命令在仅有 `lo` 的网络命名空间内执行，假定独立工作区已有 `proto/egm_pb2.py`。

```bash
cd ~/yumi_egm_ws
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=94
PYTHONPATH="$PWD/proto:$PYTHONPATH" python3 src/yumi/yumi_egm_hw/test/test_launch_udp.py
```

测试以 127.0.0.1 模拟双臂并直接检查原始 EGM 回包。右腕第 6 轴的 partial action 只应改变右臂 joints[5]。随后以应用程序的 14 轴顺序发布全量 topic 命令，左臂第 7 轴只应改变左臂 externalJoints[0]。同时检查 250 Hz 和 partial goal 配置。此测试不验证实机运动。

### 速度前馈隔离回环

在上述仅有 `lo` 的网络命名空间内，从构建工作区根目录运行，使用本工作区的 install 和协议文件。每次测试使用独立的空目录记录数据。

```bash
export PYTHONPATH="$PWD/proto:$PYTHONPATH"
probe=src/yumi/yumi_egm_hw/test/v1_loop.py
V1_RUN="$(mktemp -d)" python3 "$probe"
V1_RUN="$(mktemp -d)" EGM_LAUNCH_TEST=1 python3 "$probe"
V1_RUN="$(mktemp -d)" EGM_ENDURANCE=1 python3 "$probe"
```

第一项检查 14 轴顺序、换向、限速和归零。第二项用已安装的 EGM launch 验证双臂成组接管、非零前馈和归零。第三项使用默认参数验证持续接管。所有检查均使用模拟反馈，不评估实机动力学。
