# YuMi 双臂速度控制器

该 ROS 2 Jazzy 插件独占 14 个速度命令接口。专用入口为
`ros2 launch yumi_velocity_controller yumi_egm_velocity.launch.py`，默认两端都是
`127.0.0.1`，不启动夹爪或 MoveIt。全局默认值已做隔离回环验证。

仅此入口加载带看门狗的 `velocity_controller`。原有左右速度转发控制器不经过此插件，
旧的两个 `Float64MultiArray` 话题没有这层保护。位置轨迹入口与 RAPID 保持不变。

## 速度接管顺序

专用入口先启动状态广播。等待程序只读订阅 `/yumi/joint_states`，在唯一反馈源的 14 轴数据
连续稳定 500 ms 后才启动一次速度控制器。记录时间和接收时间均需满足窗口，间隔超过
20 ms、反馈过期或任一轴峰峰值达到 0.1° 时重新计时。等待超过 110 秒或来源不唯一则不加载，
驱动原有的接管检查仍生效。未接管也可能处于 EGM 位置回送中，按现场规程停机排查，
不要反复尝试。激活控制器后仍需独立的人工使能。

默认、10 mm/s 和 30 mm/s 配置共用 0.1° 的启动静止阈值，适用于全部 14 轴。
驱动另外检查相对静止窗口起点的偏差，要求每轴小于 0.05°。
固定路径的参数和流程见[右臂直线往返](../yumi_cartesian/README.md)。

## 指令与恢复

所有接口的前缀为 `/yumi/velocity_controller/`。

| 接口 | 类型 | 用途 |
|---|---|---|
| `commands` | `yumi_velocity_controller/msg/DualArmVelocity` | 一帧同时更新双臂，单位 rad/s |
| `status` | `std_msgs/msg/String` | 50 Hz 状态与故障原因，如 `FAULT TIMEOUT` |
| `enable` | `std_srvs/srv/Trigger` | 仅在 DISABLED 时请求使能 |
| `stop` | `std_srvs/srv/Trigger` | 主动请求双臂减速，保持已有故障 |
| `reset` | `std_srvs/srv/Trigger` | 仅在 FAULT 时人工确认，返回 DISABLED |

服务成功仅表示请求已排队，实际转换以状态和关节反馈为准。只使用一个本机指令源。
每帧的 `monotonic_ns` 是生成本次指令时同一台 Linux 主机的 CLOCK_MONOTONIC 纳秒值
（Python 可用 `time.monotonic_ns()`）。`sequence` 从 1 开始递增。
`velocity` 固定 14 项，左臂在前，右臂在后，每臂顺序为 J1、J2、J7、J3、J4、J5、J6。
静止臂也须填满七个零。不同主机、墙上时间和仿真时钟不适用。
转发旧数据必须保留原始时间和序号。若上游给冻结的结果重新编号并打新时间戳，
看门狗无法识别，视觉源的时效还需独立检查。

1. 激活后输出全零。14 轴连续 300 ms 反馈峰峰值均小于 0.1° 后进入 DISABLED。
   进入 DISABLED 后继续统计自上次重新计时起的峰峰值，达到阈值或更新间隔超过 20 ms
   会回到 SETTLING。主动停止和故障恢复仍须通过 0.03° 静止检查。
2. 先持续发布新鲜的全零帧，再人工请求 enable。进入 READY 后只接受使能后生成的全零帧
   作为首帧。确认 RUNNING 后才可发送非零速度。建议本机指令源 100 Hz。
3. READY 和 RUNNING 均执行 100 ms 看门狗。250 Hz 循环按单调时钟检查，
   使能后首帧从使能时刻计时，之后从最近有效指令的生成时刻计时。
   过期、未来、重复或倒序的帧不能续期。超时后到达的新帧也不能解除锁定。
4. 若无故障，stop 后持续写零，经过 STOPPING 回到 DISABLED。
   超时、非有限速度、超限或反馈无效时，双臂进入 BRAKING 并保持零速请求，
   由 EGM 驱动按其加速度限制减速。静止检查通过后进入 FAULT。100 ms 是检测阈值，
   机械停稳还需考虑调度、通信、制动和负载。通信或硬件故障须单独排查。
5. 故障原因排除并按现场规程确认停稳后，人工 reset，再单独 enable 和零速接管。
   复位不会恢复旧命令。锁存在进程内，整套进程重启后仍需人工使能。
   不要用退出进程代替停机，软件保护不能替代独立急停和现场安全装置。

[配置](config/velocity.yaml) 在配置控制器时读取。指令超时默认 100 ms，可调短，
速度上限默认 1°/s，参数上界 10°/s。速度超限锁定双臂。底层 EGM 通信和写入超时保持原值。
此版本不限制相对起点的位移或单次运动时长，持续的新鲜错误指令仍可能令双臂持续运动。

## 隔离回环复测

在单独的 ROS 2 Jazzy 工作空间中构建，假设源码位于 `src/yumi`，协议依赖已就绪。
在只有 lo 网卡的独立网络命名空间中运行测试，使用独立 ROS 日志目录。
回环脚本会拒绝存在其他网卡或未限制 ROS 发现范围的环境。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src/yumi --packages-up-to yumi_velocity_controller
source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=86
export ROS_HOME="$(mktemp -d)"
proto=src/yumi/dependencies/egm/abb_libegm/proto
protoc -I"$proto" --python_out="$ROS_HOME" egm.proto
export PYTHONPATH="$ROS_HOME:$PYTHONPATH"
colcon test --packages-select yumi_velocity_controller yumi_egm_hw --return-code-on-test-failure
colcon test-result --verbose
python3 src/yumi/yumi_velocity_controller/test/loopback.py
python3 src/yumi/yumi_egm_hw/test/test_launch_udp.py
```

双臂测试读取两个模拟 UDP 对端的 `planned` 和 `speedRef`，检查关节顺序、断流、
重放、超限、锁定、复位、重新使能及主动停止。最后一项独立验证原位置控制的 action 与 topic。
