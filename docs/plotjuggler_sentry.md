# sentry 的 PlotJuggler 最小接入

当前仅在 `src/sentry.cpp` 复用现有 `tools::Plotter`，由 `configs/sentry.yaml` 控制：

```yaml
plotjuggler:
  enabled: false
  host: "127.0.0.1"
  port: 9870
  max_hz: 50.0
```

将 `enabled` 改为 `true`，重新编译并运行 `sentry`；后续仅改 YAML 时重启即可。
缺少配置也默认关闭；`max_hz` 范围为 1～1000，实际频率还受主循环帧率限制。
远程查看时，`host` 填 PlotJuggler 所在电脑的 IPv4 地址。

PlotJuggler 选择 **UDP Server → 9870 → JSON**，消息时间戳选择 **`t`**，单位秒。
将 `/target_yaw`、`/cmd_yaw` 与 `/feedback_yaw` 拖到同一图，pitch 同理。
输出包括 MPC 前参考、命令的角度/角速度/角加速度、
`cmd_mode`（0 不控制、1 跟随、2 跟随且开火），以及最新反馈的角度、角速度。
参考和命令单位为 rad、rad/s、rad/s²；反馈按现有电控约定从
度/度每秒换算，pitch 角度和速度均取反。核对电控单位、方向及零点后再比较曲线。

`t` 是本次主循环绘图快照时间。反馈在绘图时重新调用 `gimbal.state()` 获取，不复用
检测前读取的旧 `gs`。这些值适合看趋势，**没有严格对齐采样时间，也不代表实际串口发送确认**。
关闭时不创建 Plotter、不构造 JSON；开启后仅在限频条件满足时编码和发送。
沿用原有同步 `Plotter::plot()`，本版没有增加后台线程或非阻塞 socket。

## 对比 MPC 前后 yaw

| 字段 | 含义 |
| --- | --- |
| `target_yaw` / `target_pitch` | `Plan::target_yaw` / `target_pitch`，当前规划时刻的 MPC 前参考角 |
| `target_yaw_vel` | 当前参考的 yaw 角速度，换板处按 Planner 的现有逻辑取 0 |
| `cmd_yaw` / `cmd_pitch` | MPC 后提交给 `Gimbal::send()` 的角度 |
| `cmd_yaw_vel` / `cmd_yaw_acc` | MPC 后命令的 yaw 角速度 / 角加速度 |
| `target_w` | 本帧跟踪目标的模型自转角速度（rad/s），不是云台 yaw 角速度 |
| `lock_id` / `aim_point_id` | Planner 当前锁板 / 瞄准点 ID；有效控制时 `-1` 表示跟踪旋转中心 |
| `target_present` | 本帧是否有跟踪目标（1 有、0 无） |

这里的“原始 yaw”是已经选板、预测和补偿、但尚未经过 MPC 平滑的参考，
对应 Planner 的 `traj(0, 0) + yaw0`（归一化后），不是像素偏差或未经跟踪的 PnP 测量。
`target_yaw` 与 `cmd_yaw` 来自同一次 `plan()`，适合直接比较 MPC 前后变化。
没有有效规划（`cmd_mode=0`）时，三个参考字段为 JSON `null`；没有跟踪目标时 `target_w`
也为 `null`。不要把缺失点连线或零值命令当作有效参考，应结合 `cmd_mode`、`target_present` 判断。

建议分成三张共用时间轴的图：

1. `target_yaw`、`cmd_yaw`、`feedback_yaw`：看参考跳变、规划过渡和云台跟随。
2. `lock_id`、`aim_point_id`、`cmd_mode`、`target_present`：看换板、跟踪中心及失控/重接管时刻。
3. `target_w`、`cmd_yaw_vel`、`cmd_yaw_acc`：看目标是否持续旋转、命令是否反复加减速或加速度饱和；按需要分轴。

参考跳变与板号变化重合时优先查换板；参考跳变但板号不变时查跟踪和姿态估计。
当前参考稳定而输出仍摆动时，再检查 MPC 的完整未来参考、实际规划周期和求解状态：
MPC 使用整段预测参考，不能仅凭当前 `target_yaw` 就判定求解器异常。
yaw 在 ±π 附近会回绕，跨边界时先展开角度再判断跳变。限频采样可能漏掉短暂换板，
需要时提高 `max_hz`，但实际发布频率不会超过主循环频率；这些字段不会改变 MPC 或串口协议。

## 下次测试功能备忘（当前未启用）

以下是此前讨论并实现过的扩展方案；本轮按最小接入要求撤回，保留设计记录，后续按测试需要选择：

- 在 `Gimbal::write_packet(VisionToGimbal)` 写入成功后记录命令；在 `0x5A` 反馈完整且 CRC 合法后记录反馈。
  需要包含看门狗的 `mode=0` 停止帧，不能只记录主循环提交值。
- 统一使用上位机 `steady_clock` 和同一起点；反馈保留当前接收线程读取帧头时的时间戳。
  以反馈时间 `t` 匹配此前最近一次成功发送的命令，命令保持上一值，不能匹配未来命令或插值命令。
- 独立绘图线程负责 JSON 和 UDP；收发线程只复制定长数据。曾采用两个各 2048 条的固定容量缓冲，
  默认 50 Hz、30 ms 显示延迟；每次取已到期的最新反馈，避免积压后补发。
- 非阻塞 UDP，发送失败丢弃，不重试。关闭时不创建线程、缓冲或 socket。
- 发送失败、重连、历史溢出后应将无法确认的命令标为未知；没有新反馈时不重复旧样本。
  记录 `cmd_valid`、反馈序号、命令时间差、显示延迟、缓冲溢出与 UDP 发送失败计数。
- 反馈单位、yaw/pitch 正方向可配置，并保留协议原始值；误差曲线应先统一坐标、零点、单位，yaw 误差归一化。
- 该方案仍只是上位机时间轴对应。若要 MCU 同周期对应，需下位机同一控制周期回传
  实际采用的目标值、测量值，以及采样时间或周期序号。

此前扩展版已通过时间边界配对、未来命令排除、历史缺失/溢出、配置校验、本机 UDP、退出测试，
并完成仅自瞄模式的 `sentry` 构建，未实机验证。对应新增模块和测试已移除；将来恢复时需重新验证。
