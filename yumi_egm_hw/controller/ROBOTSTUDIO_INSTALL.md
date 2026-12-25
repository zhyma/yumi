# YuMi RW 6.12 双模式菜单与 Key 1 复位

<a id="deployed"></a>
## 当前实机部署版

[deployed/](deployed/) 保留控制器文件的原始 CRLF。三份模块配套使用，`ROS_motion_left.mod` 对应 `T_ROB_L`，`ROS_motion_right.mod` 对应 `T_ROB_R`，`ROS_stateServer.mod` 对应 `ROS_StateServer`。
`SIO_EGM.cfg` 是四个 UDPUC 设备的增量配置。Ubuntu 预设 `192.168.125.202` 使用 `YUMI_EGM_L/R`，Windows 预设 `192.168.125.5` 使用 `YUMI_WIN_L/R`，两组均为左 6510、右 6511。

使用连续运行模式。三个任务从入口启动，确认 Ubuntu 接收端就绪后选择 `EGM → 202 → OK → Confirm`。双臂先执行 `EGMGetId` 和 `EGMReset`，三任务同步后用 `ExitCycle` 跨周期复核选择。随后双臂执行到当前姿态的 `MoveAbsJ`，有运动可能。
遇到 `ERR_UDPUC_COMM` 时，该臂复位 EGM ID，等待 1 秒再建会话，不重复入口运动。Ubuntu 驱动锁存故障后仍需人工排查并重新启动。

## 旧版模板说明

以下各节仅适用于 `scripts/prepare_controller.py` 生成的旧版。该脚本不会生成 `deployed/` 中的文件。下文的两设备配置、菜单和重连流程均仅适用于旧版。

目标：RobotWare 6.12.00.00，689-1 已安装，RobotStudio 2025 (25.5.11605.0)。
备份还记录了 StateMachine 1.01.0003.00；建立虚拟控制器时需准备匹配的 RobotWare 和 Add-In 安装介质。RobotStudio 版本与 RobotWare 版本不是同一个概念。

**先用虚拟控制器验证。** 本版沿用已有的实体 Key 1（横线键）`System → Move PP to main`。无需改绑按键，也无需 Production Window。触屏菜单只在三个任务从入口一起启动时出现，单按 Key 1 只重置程序指针。

**夹爪仍使用原程序。** 全局复位可能也重置夹爪的程序指针。两个夹爪任务从入口执行时会先开合、标定并移动。它们不会等待双臂菜单，选 Cancel 也阻止不了独立任务的动作。不要带着工件全局复位后重启。首轮只选择下述三个任务，确认四个 `T_GRIP_*` 不会随 Start 执行，并检查后续重新启用时的入口。仅在 ROS 关闭夹爪不足以阻止控制器端初始化。

## 文件和任务

- `ROS_motion_left.mod` → `T_ROB_L`，替换旧同名模块，入口仍为 `main_left`。
- `ROS_motion_right.mod` → `T_ROB_R`，替换旧同名模块，入口仍为 `main_right`。
- `ROS_stateServer.mod` → `ROS_StateServer`，入口 `main`，两种模式都要运行，负责显示唯一的选择菜单。
- `SIO_EGM.cfg` → 仅新增两个 Transmission Protocol 设备的配置片段。
- `manifest.json` → 原始 ZIP 的 SHA256 和副本中被修改的文件清单。

整个新目录包含原备份的副本，但推荐仅导入 `EGM_INSTALL` 中的增量文件，不直接整机恢复。
原始备份已先压缩并逐文件校验，随后才创建副本；原始目录不修改。
副本中的 `RAPID/TASK1` 对应 T_ROB_R，`RAPID/TASK2` 对应 T_ROB_L，`RAPID/TASK3` 对应 ROS_StateServer。
副本 HOME/ROS/RWS 中同名模块也同步更新；HOME/ROS/ABB_driver 历史文件保留，不用于 EGM。

## 先在 Windows 虚拟控制器校验

1. 在 RobotStudio 中用原备份及匹配的 RW 6.12/选件/Add-In 建立虚拟控制器。
2. 核对已有 T_ROB_L、T_ROB_R 任务和 ROB_L、ROB_R 机械单元，保留任务入口和夹爪任务。
3. 停止任务，同时替换上述三个 RAPID 模块，原任务的 ROS_common、ROS_socket、ROS_messages 等系统模块保留。检查整个程序，不能混装旧单模式模块或保留重复入口。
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

## 每次切换的操作顺序

以下流程先在虚拟控制器验证。确认没有未完成的轨迹，按现场规程停止控制器端任务，确认双臂静止并切至 Motors Off，再关闭上一台电脑上的 ROS 控制程序。不要以 ROS 退出代替停机。两台电脑不能同时控制双臂。

1. 在 Control Panel → ProgKeys 核对 Key 1。在任务面板确认 `T_ROB_R`、`T_ROB_L` 和 `ROS_StateServer` 三项都参与本轮。按 Key 1 后，检查三者程序指针分别在 `main_right`、`main_left` 和 `main`。如有遗漏，停止切换，逐任务核对 PP。普通暂停后仅按 Start 可能从断点继续。
2. 确认工作区域安全并按现场规程使能，再从三个入口启动。等待示教器出现一次 `YuMi arms: select control (60s)`。下面的选择使用屏幕软键，与实体按键相互独立。选择后会进入相应分支，**没有第二次运动确认**。
3. 选择 `RWS/TCP` 时，等状态服务器显示等待连接后，再启动旧电脑的 ROS 1 Noetic `bimanual_rws` 默认位置控制或 ROS 2 TCP，两者择一。沿用 11002 的关节状态和指令格式。初验可用 ROS 2 的 `ros2 launch yumi_launch yumi_bringup.launch.py controllers:=none start_gripper:=false`。旧电脑的 launch 若同时连接夹爪，应先分开验证。ROS 1 的旧 `use_egm=true` 路径不在兼容范围。
4. 选择 `EGM` 前，先在菜单等待时启动 Ubuntu 的 `ros2 launch yumi_launch yumi_egm_bringup.launch.py`。确认 UDP 接收端就绪，再点 `EGM`。注意 ROS 默认激活等待只有 30 秒，与菜单的 60 秒分别计时。任一端超时均重新建立会话。此模式下状态服务器在等待循环中，不监听 TCP 11002。
5. 选择 `Cancel`、菜单超时或三方选择不一致时，程序进入停止循环，不选默认模式。待所有任务确认停止后，从步骤 1 重新开始。TCP 断线或运动异常会报告错误，不再执行旧版单任务 ExitCycle 重连。先按现场规程停机并排查错误，再统一复位。不要用反复按 Start 代替复位。

## 虚拟控制器验收清单

- 核对三个同名全局 PERS、四个 WaitSyncTask 同步点和任务名。每轮先清零，再由各任务写入自己的就绪标识，服务器读取一次软键，三方锁定各自的模式并核对。禁止运行中修改共享变量。同步只用于启动，不保证两臂轨迹同步。
- 分别缺一个任务、保留上一轮的共享值、取消、等待超过 60 秒以及取消后只按 Start。应无双臂运动指令和新 TCP 会话，检查超时事件。
- 用隔离的测试对端验证 TCP → EGM → TCP。核实旧套接字关闭、EGMReset 清理前次连接、TCP 等新目标、11002 与 EGM 互斥。逐个验证断线、重置和故障恢复，记录两臂实际响应。
- 确认 Key 1 在本机的任务范围。测试时保持夹爪任务停用，另行验收夹爪。以上检查尚未在 RobotStudio 或实机执行。

## 实机导入与首次联调

虚拟检查通过后，在现场再做一份当前实机备份，以防本地旧备份与实机已有变化。
通过 RobotStudio 对实机做相同的增量导入，不覆盖标定、工具、网络、夹爪模块或整个 SYS/MOC 配置。
程序使用 tool0，请先核实现场负载/工具数据；不要把不匹配的负载设置直接用于联调。

EGM 模块会先向 CJointT() 的当前姿态执行 MoveAbsJ，以建立 fine point；这也是运动指令。
随后进入七轴 EGM 位置引导，采样 4 ms、最大速度偏差 10 deg/s、通信超时 0.1 s。
CondTime=3600 是连续满足收敛条件的时间，不是固定运行 3600 秒；返回后 Stop，不自动开始下一次会话。
这两个任务不构成 MultiMove 严格同步，双臂时间差需要测量。

默认只启动状态广播器，但 EGM 会回复当前位置参考值，因此这不是被动旁听模式。

收到两臂反馈后，按示教器轴号逐一核对。ROS joint_1..6 分别对应原始 EGM joints[0..5]，joint_7 对应 externalJoints[0]。
ROS 用 rad，EGM 用度。上层按名称使用 1,2,7,3,4,5,6 顺序。确认双臂所有轴，尤其是 6 轴和 7 轴，再进入运动验证。
反馈、状态或 ROS 写入超时会锁存故障，停止两条 UDP 回复，由控制器通信超时机制退出 EGM。其实际停机过程必须现场验收，不能把 ROS 断开当作已确认停机。
恢复时先确认两臂已停，停止任务和 ROS，排查原因，再重置程序指针/会话并重新启动。不会自动重放断线前目标。

## 回退到旧版程序

正常使用 TCP 只需选 RWS/TCP。若要撤销本次安装，停机后从安装前现场备份中的 `RAPID/TASK1、TASK2、TASK3/PROGMOD` 恢复三个原模块，按任务入口核对。不要使用旧 HOME 示例。仅为回退通信配置时撤销本次新增的两个 UDPUC 设备，保留其他通信配置。按 RobotStudio 提示重启并重新检查程序。

## 参考

- [ABB RW6 EGM 手册（3HAC073319）](https://library.abb.com/d/3HAC073319-001)
- ABB RAPID 指令参考中的 [TPReadFK](https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf#page=832) 和 [WaitSyncTask](https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf#page=1016)
- [abb_libegm：协议与依赖](https://github.com/ros-industrial/abb_libegm)
