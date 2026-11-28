# YuMi ROS 2 功能对照表

基线提交：`4e0015d62eafef83796412c6c827f545ef38a633`（`bimanual_ros2`）
目标平台：Ubuntu 24.04 / ROS 2 Jazzy
状态含义：`未开始`、`进行中`、`离线通过`、`实机通过`、`历史保留`、`替代实现`

“离线通过”仅表示相应的静态、单元或 mock 测试已通过，不代表 RobotWare 6.12 实机验收。

| 编号 | ROS 1 功能/入口 | ROS 2 目标 | 计划阶段 | 测试 | 状态 | 备注 |
| --- | --- | --- | --- | --- | --- | --- |
| F01 | `YumiHWRapid` 双臂状态/命令 | `YumiRapidSystem` ros2_control 插件 | P2/P4 | T02/T03/T04/T12 | 进行中 | 插件已编译；待 TCP mock 生命周期测试 |
| F02 | 14 轴位置模式（mode 10） | position command interfaces | P4/P6 | T04/T06 | 进行中 | 全局模式与保持策略已实现，待 mock 集成 |
| F03 | 14 轴速度模式（mode 15） | velocity command interfaces | P4/P6 | T04/T06 | 进行中 | 全局模式与零速度策略已实现，待 mock 集成 |
| F04 | 左/右/双臂轨迹控制 | ROS 2 joint_trajectory_controller | P6 | T06 | 进行中 | YAML 与四个 profile 已迁移，待 mock 执行测试 |
| F05 | 单关节 Float64 控制入口 | ROS 2 兼容适配节点 | P6 | T06 | 未开始 | 按关节名映射 |
| F06 | `YumiGrasp` 抓取/释放服务 | 同名 ROS 2 service | P5 | T05 | 进行中 | rosidl/rclcpp 入口已编译，待 TCP mock 与实机 |
| F07 | 左/右夹爪 Float64 effort topic | rclcpp topic 兼容入口 | P5 | T05 | 进行中 | 串行写入且安全初值为 0；零语义待实机核实 |
| F08 | `/yumi/gripper_states` | ROS 2 JointState | P5 | T05 | 进行中 | 按 sequence/left/right 解码，未收到状态不发布；待 mock |
| F09 | `/yumi/joint_states` 与 remap | 单一按名称聚合的 `/joint_states` | P5/P6 | T04/T05 | 未开始 | 不依赖数组下标 |
| F10 | default/robot_centric xacro | Jazzy xacro + ros2_control 标签 | P3 | T10 | 离线通过 | 两种入口 xacro/check_urdf 通过，14 轴控制标签通过静态核对 |
| F11 | 两侧夹爪 mimic | URDF/SDF 标准 mimic | P3/P9 | T10 | 进行中 | URDF mimic 已保留，未导出 command interface；待验证 |
| F12 | RViz 显示 | RViz2 display launch | P3 | T10 | 离线通过 | 共享 bringup 默认启动实时 RobotModel；MoveIt 入口使用单独 MotionPlanning 窗口；实机视觉对照待验 |
| F13 | 四种实机 launch | 四个 `.launch.py` 兼容入口 | P6 | T06 | 进行中 | 共享 bringup 已实现，默认无 EGM/Gazebo；待 mock/实机 |
| F14 | 四种 Gazebo Classic launch | Gazebo Harmonic/ros_gz | P9 | T10 | 未开始 | 不启动真实 IP 连接 |
| F15 | MoveIt left/right/both groups | MoveIt 2 同语义配置 | P7 | T07 | 离线通过 | 三组均完成 OMPL mock 规划，保留原 SRDF 碰撞表 |
| F16 | MoveIt fake demo | MoveIt 2 mock demo | P7 | T07 | 离线通过 | 统一 mock launch、RViz2 及右臂 MoveGroup 执行通过；取消待验 |
| F17 | MoveIt RWS online | MoveIt 2 + 14 轴真实控制器 | P7/P11 | T07 | 进行中 | controller mapping 与 partial goal mock 通过；实机 MoveIt 执行待验 |
| F18 | TRAC-IK | Jazzy 可用的 TRAC-IK 插件 | P7 | T07 | 进行中 | 当前使用已安装 KDL；Jazzy 环境未安装 TRAC-IK，正式选型待验 |
| F19 | 相机曝光/连续触发 | rclcpp + 经核实的 RWS 窄接口 | P8 | T08 | 未开始 | 不修改控制器端 RAPID |
| F20 | Python FTP 图像服务器 | Python 3/rclpy 独立 FTP 线程 | P8 | T09 | 未开始 | 保留左右 mono8 topic |
| F21 | 独立 verbose FTP 工具 | ROS 2 安装后的诊断入口 | P8 | T09 | 未开始 | 地址、端口、目录参数化 |
| F22 | 速度正弦测试 | ROS 2 参数化测试节点 | P10 | T11 | 未开始 | 默认只面向 mock |
| F23 | 速度轨迹测试 | ROS 2 参数化测试节点 | P10 | T11 | 未开始 | 退出时发送停止命令 |
| F24 | rqt perspective | ROS 2 可用配置或说明 | P10 | T11 | 未开始 | 需核实插件可用性 |
| F25 | setup assistant/warehouse/benchmark/joystick | Jazzy 辅助入口 | P10 | T11 | 未开始 | 逐项验证实际用途 |
| F26 | 旧 `abb_driver` 双端口入口 | 当前后端兼容映射或独立最小后端 | P10 | T11 | 未开始 | 不与 11002 后端同时占用 |
| F27 | EGM 源码与配置 | 从构建及默认入口断开 | P1 | T01 | 离线通过 | ROS 2 已发现包不声明 EGM；旧 `yumi_hw` 被显式隔离 |
| F28 | RAPID/CameraJobs/固件备份 | 只读历史资产 | P10 | 审阅 | 历史保留 | 本次不修改、不部署 |

## 已确认的旧入口

- 实机：`yumi_pos_control.launch`、`yumi_vel_control.launch`、`yumi_traj_pos_control.launch`、`yumi_traj_vel_control.launch`。
- 仿真：同名前缀为 `yumi_gazebo_` 的四个入口。
- MoveIt：`demo.launch`、`demo_online.launch`、`rws_online.launch` 及辅助 launch。
- 相机：`rws_continuous_trigger`、`ROS_cameras_FTP_server.py`、`standalone_verbose_FTP_server.py`。
- 测试：`test_vel_control`、`test_traj_vel_control` 与 rqt perspective。

## 当前环境约束

2026-11-27 的初次盘点仅有 ROS 2 Jazzy desktop。实施过程中已安装 xacro、ros2_control 4.50.0、ROS 2 controllers 4.43.1 和 MoveIt 2 2.12.4；仍未发现 TRAC-IK 或完整 Gazebo ROS 集成包。P7 已完成 KDL/OMPL mock 阶段，TRAC-IK 与实机执行仍待验证；P9 仍受 Gazebo 依赖约束。
