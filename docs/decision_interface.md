# 决策接口（auto-aim ↔ 决策）

> 权威来源是决策仓库的 `sentry_interfaces` 消息与 `docs/INTERFACES.md`；本文从 auto-aim 视角说明它在链路中的角色与改动点。

## 角色

auto-aim 是上位机与 MCU 的**通信网关**：串口（`/dev/ttyACM0` @ 115200，`io::Gimbal`）由 auto-aim 独占，
决策/导航不直接接触串口。与决策的交互全部发生在 ROS 图上。

```text
MCU  <--串口-->  auto-aim (io::Gimbal)
                     │  ROS (sentry_interfaces)
                     ▼
                 决策 (RosIoNode)
```

## 上行（auto-aim 发布，决策订阅）

| 话题 | 消息 | 数据来源 |
| --- | --- | --- |
| `/sentry/game_info` | `GameInfo` | `Gimbal::referee_state()` |
| `/sentry/online_info` | `SentryInfoOnline` | 同上 |
| `/sentry/team_info` | `TeamInfo` | 同上 |
| `/sentry/offline_info` | `SentryInfoOffline` | 自瞄视觉 / 本机状态（`is_get`/`armor_pos`/`armor_num` 待接入） |

`Publish2DecisionMaking` 每 10ms 检查一次 `RefereeState.sequence`，有新帧才发布。

## 下行（决策发布，auto-aim 订阅）

| 话题 | 消息 | 处理 |
| --- | --- | --- |
| `/sentry/decision_command` | `DecisionCommand` | `Subscribe2Decision` 接收后按 v1 组帧下发 |

下行每条命令携带一个动作；`value` 是裁判 0x0120 要求的**累计目标值 / 电平位**（见
[serial_protocol.md](serial_protocol.md) §2.3）。**没有回执**：MCU 只更新 0x0120 状态并转发，
决策侧通过裁判 0x020D 上行校验是否生效，未生效则重发同一目标。

## 与串口帧的关系

- **当前**串口协议见 [docs/serial_protocol.md](serial_protocol.md)。
- 现有高频控制帧（`VisionToGimbal` / `NavToGimbalV2`）**保持不变**。
- 旧的 4 字节 `DecisionToGimbal`（`ifreload`）已从代码移除，由 §2.3 的统一帧取代。
- 新帧为低频、带 `version`/`type`/`length` 与 `crc16` 的统一帧；v1 字节布局、累计值 / 电平语义见 [serial_protocol.md](serial_protocol.md) §2。

## 构建依赖

默认检查 ROS 2 与 `sentry_interfaces`，依赖齐全时生成完整哨兵程序和 ROS 通信测试。
`sentry_interfaces` 位于决策仓库 `sentry_decision_RM27/src/sentry_interfaces`；完整模式需要
source 对应 ROS 2 环境及决策工作区的 `install/setup.bash`。

缺少依赖不会阻断整个仓库：CMake 警告会列出缺失包以及受影响的 `sentry*`、
`publish_test`、`subscribe_test`，其余兵种、标定程序和普通测试仍然可用。缺依赖时显式构建
这些受影响目标会失败并再次显示修复方式，也不会静默生成一个缺少决策、导航能力的实车程序。

只调试相机、识别、跟踪、规划和云台控制，不需要决策及导航通信时，可在同一个 `build`
目录中显式启用仅自瞄模式：

```bash
cmake -S . -B build -DSENTRY_AIM_ONLY=ON
cmake --build build -j
```

该模式仍会生成 `sentry`、`sentry_debug`、`sentry_bp` 和 `sentry_multithread`，但其中的
ROS 2 通信接口为空实现，不发布裁判信息、不接收决策命令，也不提供导航桥。

`SENTRY_AIM_ONLY` 会保存在 `build/CMakeCache.txt`。由于通常不会频繁切换模式，本项目统一
使用 `build` 目录；需要恢复默认依赖检查时，删除 `build` 后重新配置，或在 source 完整环境后
显式执行：

```bash
cmake -S . -B build -DSENTRY_AIM_ONLY=OFF
```

## 当前进度

- [x] 上行：`GameInfo` / `SentryInfoOnline` / `TeamInfo` 有数据（统一帧）；`Offline` 的视觉字段待在 auto-aim 侧接入。
- [x] 下行：`Subscribe2Decision` 收到命令后按 v1 组帧经串口下发（`Gimbal::send_decision_command`）。
- [x] 取消回执：删除串口 `type=0x03` 与 ROS `DecisionAck`，改由决策侧用裁判上行校验。
- [ ] MCU 侧实现 §2 的 v1 帧（上行裁判 / 下行决策），并维护 0x0120 状态。
- [ ] 上行帧扩展（`Offline` 视觉字段、雷达等后续再加）。
