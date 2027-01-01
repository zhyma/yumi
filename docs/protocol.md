# YuMi 非 EGM TCP 协议契约

本文件固定 PC 端移植所依据的协议。信息源为当前仓库的 C++ 与 RAPID 文件；所有标记“待实机核实”的项目必须在 RobotWare 6.12 环境复核。

## SimpleMessage 帧

所有字段采用 32 位 little-endian 表示（目标控制器需在 P11 再确认）：

```text
uint32 frame_length  # 不含自身 4 字节，包含 header + payload
int32  message_type
int32  communication_type
int32  reply_code
byte[] payload
```

- `communication_type`: topic=1、service request=2、service reply=3。
- `reply_code`: invalid=0、success=1、failure=2。
- 接收端必须处理 TCP 分包与粘包，拒绝小于 12 字节或超过配置上限的 frame。
- 整数和 Float4 必须恰好为 4 字节；NaN/Inf 状态及命令均拒绝。

## 双臂（端口基线 11002）

- 消息类型：10（仓库中的 standard joint message）。
- payload：`uint32 sequence` + 20 个 Float4，共 84 字节。
- header + payload 为 96 字节；含长度前缀的 wire frame 为 100 字节。
- 槽位 0..6：左臂 RAPID `rax_1..rax_6,eax_a`。
- 槽位 7..13：右臂 RAPID `rax_1..rax_6,eax_a`。
- 槽位 14：命令全局 mode，position=10，velocity=15。
- 槽位 15..19：保留，发送为 0；接收时保留但不映射为关节。
- 单位：位置 rad，速度 rad/s；RAPID 侧负责与 degree 系转换。
- 握手：机器人发送一份状态后等待下一份目标。PC 即使没有新用户目标，也必须用已定义的保持/零速度策略应答。
- ROS/轨迹常用每臂顺序是 `1,2,7,3,4,5,6`，协议顺序是 `1,2,3,4,5,6,7`；必须按名称映射。

待实机核实：运行中的 6.12 脚本是否仍保持消息类型、sequence、字节序、20 槽、mode 位置及端口完全一致。

## 夹爪（命令 13000，状态 13002）

- ROS 2 夹爪命令使用 8010，每帧只指定一侧。六个小端 32 位整数依次是 `20, 8010, 1, 0, side, effort_dN`，共 24 字节。左右话题和服务接口不变，连续两帧相同也要执行两次。
- `side` 为 1（左）或 2（右）。未指定的一侧不接收动作，保持原状。驱动不再缓存另一爪上次的目标。
- `effort_dN` 为 −200 到 200 的有符号整数，单位 0.1 N。正数向内，负数向外。ROS 输入以 N 为单位，非有限数、超出 ±20 N、非零但四舍五入为零的值均拒绝。
- 精确零表示仅指定侧执行 `Hand_Stop`，就绪后执行 `Hand_SetHoldForce 0`。电机失电后不保证位置或负载。原 `release_grasp` 服务仍使用负力向外张开。发送成功不表示动作完成。
- 旧 8008 双浮点命令、错误的头、长度、侧别或范围均关闭命令连接。旧 8008 编解码函数仅供旧工具使用。不要在同一部署中混用两种版本。若夹爪未校准，丢弃该侧命令，恢复后只接受新命令。
- 状态消息类型 8009；payload 为 `uint32 sequence, left Float4, right Float4`，共 12 字节。
- 旧 `ByteArray::unload()` 从尾部取值，旧实现随后又左右交换；新实现直接按 wire 顺序解析，禁止依靠两次交换碰巧正确。
- 旧节点把反馈乘 `1e-3` 后发布为 ROS 米制位置。源单位、单指位移/总开口需在 P11 实测。
- 两条 TCP 连接中任一失败均不能报告整体初始化成功。
- 命令必须串行写入，禁止两个 ROS 回调同时拼接同一 TCP stream。

## 安全与生命周期要求

- connect、receive、send 均有有限超时；停止通过 shutdown/cancel 唤醒阻塞调用。
- stop 幂等，线程由创建它的对象持有并 join；启动失败回滚已打开的 socket。
- 断线或陈旧状态后清除旧命令，重连不得自动重播旧目标。
- 首个有效状态到达前不激活控制；位置目标初始化为当前状态，速度目标初始化为零。
- 关闭 socket 不是机器人已经停车的证明。真实失联行为由 P11 记录。

## 离线测试映射

| 测试 | 覆盖内容 |
| --- | --- |
| protocol codec | 精确长度、header、20 槽、mode、sequence、夹爪左右、NaN/Inf、非法长度 |
| socket transport | 分包、粘包、超时、对端关闭、stop 唤醒 |
| mock robot | 状态→命令→下一状态握手、延迟与断连注入 |
| ros2_control integration | 14 轴名称映射、初始化、模式互斥、陈旧反馈与重连 |
