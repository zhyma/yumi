# YuMi 双臂 EGM 速度前馈实验

这条分支从 `b5dbc84` 保存 V1 和两轮实机实验。后续任务开发可从 [第二轮笛卡尔控制](outputs/Round2-050/motion.hpp)、[执行循环](outputs/Round2-050/src/probe.cpp) 和 [EGM 驱动](outputs/Round2-050/src/yumi_egm_system.cpp) 开始。位置参考按反馈帧积分，同时下发关节速度前馈。控制器使用原来的 EGM Joint 程序。

**使用范围**　仓库根目录的 ROS 2 插件仅允许 V1 回环测试。实机实验在独立程序中运行，沿用实验时的 ROS 2 Jazzy、双臂数值关节顺序和固定任务窗口。T7 验证了两条预设的在线更新，尚未接入任意速度流、视觉或真实任务负载。原来的位置控制分支为 `bimanual_ros2_egm`。

| 代码 | 内容 | 数据 |
|---|---|---|
| [V1 回环](../../yumi_egm_hw/test/v1_loop.py) · [V1-lab](outputs/V1-lab) | 14 轴回环、J6 单臂及双臂低速实机试验 | [J6 指标](results/V1-J6-metrics.csv) |
| [Cartesian](outputs/Cartesian) | 首次笛卡尔往返与停止检查 | [初次测试记录](results/Cartesian-run.md) |
| [Next](outputs/Next) · [Resume](outputs/Resume) | T1–T4 三档速度、事件制动、停稳方式与定位补测 | [首测](results/Round1.md) · [补测](results/Round1-complete.md) |
| [Round2-050](outputs/Round2-050) | T5–T7 三轴往返、双臂独立运动和在线换速转向 | [实测](results/Round2-field.md) · [指标](results/round2-metrics.json) · [抓包复核](results/round2-checks.json) |
| [离线分析](analysis) | 位置轨迹与速度前馈对照、起步和事件停止 | [时延报告](results/Latency.md) · [分段拟合](results/Round2-lag.csv) |

## 控制器版本

[部署文件](../../yumi_egm_hw/controller/deployed) 沿用基线提交，包含 `T_ROB_L` 和 `T_ROB_R` 对应的左右运动模块、`ROS_StateServer` 对应的状态服务模块以及 `SIO_EGM.cfg` 通信增量。对应关系见 [RobotStudio 记录](../../yumi_egm_hw/controller/ROBOTSTUDIO_INSTALL.md#deployed)。实验没有修改控制器程序。此目录未覆盖整个现场系统、完整配置、标定及工具负载。历史备份和旧模板不能代替现场导出。

## 离线复核

在 Ubuntu 24.04、ROS 2 Jazzy 环境中使用。需要 colcon、xacro、ros2_control、velocity_controllers、MoveIt、Eigen、Boost、protobuf、NumPy、SciPy、bubblewrap 与 iproute2。按 [依赖清单](../../dependencies/yumi_egm.repos) 准备固定版本的 abb_libegm。以下命令从仓库根目录执行，准备脚本的可选参数为独立的 abb_libegm 源码目录。

```bash
cd experiments/egm_velocity
bash prepare.sh
bash outputs/V1/offline.sh
bash build_offline.sh Round2-050
python3 -B outputs/Round2-050/test_model.py
python3 -B outputs/Round2-050/test_supervisor.py
bash outputs/Round2-050/simulate.sh nominal
```

`build_offline.sh` 也接受 `Next`、`Resume`、`Cartesian` 和 `V1-lab`。脚本使用固定的模型输入，校验源码并编译。它不会启动实机通信、生成实机授权或改写实机校验清单。原目录中的 `build.sh`、`anchor.py` 与 `lab.sh` 为实验现场原版，部分依赖实验机的历史记录。清单包含现场构建产物的哈希，换路径或环境重新编译可能产生不同哈希。克隆仓库后用上面的离线流程复核。

## 结果边界与原始记录

第二轮的起点偏差、启动峰峰值、运动后停稳偏差和峰峰值及模型姿态误差上限为 0.5°。0.1° 用于报告标记。零速切换的峰峰值和偏差上限仍为 0.03° 和 0.05°。第一次尝试第二轮时左 J3 的波动原因未确定。夹爪基座位置来自反馈角度与运动学模型。第一次实机运行、补测和第二轮的限制不同，各次数据只能在对应试验条件下解释。程序停止时间和测得的续行距离不构成安全保证。

原始 PCAP、整段逐帧数据、运行授权、私有备份和本地构建树均留在实验机。仅在持有对应原始数据时才能重算全部报告。分析脚本按原目录结构读取 `work/next`、`work/round2-050` 和 `work/egm-sequence` 中的指定会话，输出到忽略的 `work/`。原始轨迹、模型和协议文件不会由报告反向生成。
