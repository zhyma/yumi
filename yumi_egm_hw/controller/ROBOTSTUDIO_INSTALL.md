# YuMi RW 6.12 EGM 离线导入说明

本包仅离线生成。Ubuntu 编译通过不代表 RAPID 已通过 RobotStudio 编译或实机验收。
目标：RobotWare 6.12.00.00，689-1 已安装，RobotStudio 2025 (25.5.11605.0)。
备份还记录了 StateMachine 1.01.0003.00；建立虚拟控制器时需准备匹配的 RobotWare 和 Add-In 安装介质。RobotStudio 版本与 RobotWare 版本不是同一个概念。

## 文件和任务

- `ROS_motion_left.mod` → `T_ROB_L`，替换旧同名模块，入口仍为 `main_left`。
- `ROS_motion_right.mod` → `T_ROB_R`，替换旧同名模块，入口仍为 `main_right`。
- `SIO_EGM.cfg` → 仅新增两个 Transmission Protocol 设备的配置片段。
- `manifest.json` → 原始 ZIP 的 SHA256 和副本中被修改的文件清单。

整个新目录包含原备份的副本，但推荐仅导入 `EGM_INSTALL` 中的增量文件，不直接整机恢复。
原始备份已先压缩并逐文件校验，随后才创建副本；原始目录不修改。
副本中的 `RAPID/TASK1` 对应 T_ROB_R，`RAPID/TASK2` 对应 T_ROB_L；不是按文件夹数字猜测左右。
副本 HOME/ROS/RWS 中同名模块也同步更新；HOME/ROS/ABB_driver 历史文件保留，不用于 EGM。

## 先在 Windows 虚拟控制器校验

1. 在 RobotStudio 中用原备份及匹配的 RW 6.12/选件/Add-In 建立虚拟控制器。
2. 核对已有 T_ROB_L、T_ROB_R 任务和 ROB_L、ROB_R 机械单元，保留任务入口和夹爪任务。
3. 停止任务，替换上述两个 RAPID 模块，检查整个程序。不要同时留下另一个定义 main_left/main_right 的模块。
4. 在 Configuration → Communication → Transmission Protocol 中新增（或以合并方式加载 SIO_EGM.cfg）：

   | Name | Type | Remote Address | Remote Port Number |
   |---|---|---|---|
   | YUMI_EGM_L | UDPUC | 192.168.125.202 | 6510 |
   | YUMI_EGM_R | UDPUC | 192.168.125.202 | 6511 |

   Remote Address 是运行 ROS 2 的 Ubuntu 地址，不是 Windows 笔记本地址。
   `RemoteAdress` 是 RW6 配置字段的拼写。导入后在 GUI 核实四项值。
5. 在 Motion → External Motion Interface Data 中确认 `default` 配置存在并适用于 Joint Guidance。此包不猜测生成 MOC 参数；缺少时按该 RW6 版本手册添加并检查配置。
6. 按 RobotStudio 要求重启虚拟控制器，再做 RAPID 检查。没有匹配 RW6 的编译检查前，不把生成脚本标记为实机可用。
7. 虚拟控制器若与 Ubuntu 不在同一网段，需要临时改 Remote Address 为虚拟控制器可达的 Ubuntu 地址，并相应设置 ROS 的 robot_ip；实机仍使用上表。

## 实机导入与首次联调

虚拟检查通过后，在现场再做一份当前实机备份，以防本地旧备份与实机已有变化。
通过 RobotStudio 对实机做相同的增量导入，不覆盖标定、工具、网络、夹爪模块或整个 SYS/MOC 配置。
程序使用 tool0，请先核实现场负载/工具数据；不要把不匹配的负载设置直接用于联调。

EGM 模块会先向 CJointT() 的当前姿态执行 MoveAbsJ，以建立 fine point；这也是运动指令。
随后进入七轴 EGM 位置引导，采样 4 ms、最大速度偏差 10 deg/s、通信超时 0.1 s。
CondTime=3600 是连续满足收敛条件的时间，不是固定运行 3600 秒；返回后 Stop，不自动开始下一次会话。
这两个任务不构成 MultiMove 严格同步，双臂时间差需要测量。

第一轮仅运行两臂 EGM 任务，停止 ROS_StateServer 的旧 TCP 11002 会话。夹爪任务是否一起运行按现场配置核实；ROS 端默认不启动夹爪。
先启动 Ubuntu EGM bringup，再由操作员启动两臂 EGM 任务。硬件激活默认等待 30 秒，超过后需重新启动 ROS bringup。
默认只启动状态广播器，但 EGM 会回复当前位置参考值，因此这不是被动旁听模式。

收到两臂有效反馈后逐轴对照示教器：ROS joint_1..7 的 wire 索引为 [0,1,3,4,5,6,2]，其中索引 6 是 EGM externalJoints[0]。
ROS 单位为 rad，EGM 为 deg。这个映射沿用本仓库已有 URDF/旧 EGM 映射，必须用实际姿态确认。
反馈、状态或 ROS 写入超时会锁存故障，停止两条 UDP 回复，由控制器通信超时机制退出 EGM。其实际停机过程必须现场验收，不能把 ROS 断开当作已确认停机。
恢复时先确认两臂已停，停止任务和 ROS，排查原因，再重置程序指针/会话并重新启动。不会自动重放断线前目标。

## 恢复 TCP

停止两臂和 ROS EGM bringup，确认停止后从原 ZIP 恢复原来的两个 ROS_motion 模块（T_ROB_R/T_ROB_L）。
恢复 ROS_StateServer 的旧程序运行，重新启动原来的 TCP launch。
新增 UDP 设备可以保留；不要同时启动旧 TCP 和 EGM 的运动入口。

## 参考

- [ABB RW6 EGM 手册（3HAC073319）](https://library.abb.com/d/3HAC073319-001)
- [ABB RAPID 指令参考](https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf)
- [abb_libegm：协议与依赖](https://github.com/ros-industrial/abb_libegm)
