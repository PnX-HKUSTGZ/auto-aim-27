# sentry 实时命令链路

`sentry` 使用实时相机输入，链路为：

```text
Camera + 原有姿态变换 → YOLO → Decider → Tracker / Target（Solver）
    → 最新目标快照 → SentryCommandLoop（Planner 或 Aimer）
    → 发射门控 → 原有 Gimbal 发送调度
```

检测仍为同步 YOLO，没有引入异步检测队列。所有模式下均执行检测、Decider 过滤、
解算和跟踪，并向 ROS2、Foxglove 发布结果；模式切换不会重建 Tracker。
命令线程独占瞄准器与视觉命令提交；主线程通过加锁的快照取得可视化数据。
本次不使用云台实测角度进行规划初始化、位置检查或跟随误差门控。
图像姿态解算及 yaw/pitch、角速度、角加速度的坐标约定沿用当前仓库，发送端不另加取反。

## 配置和运行

`configs/sentry.yaml` 默认使用新版 Planner：

```yaml
sentry_command:
  backend: planner
  rate_hz: 200
  input_timeout_ms: 100
  observation_timeout_ms: 100
mpc_rho: 3e-6
mpc_max_iter: 200
```

`rate_hz` 是命令循环的目标频率，不能保证求解耗时超过周期时仍达到该频率。
超期时跳过错过的周期，不补发积压命令；串口另受 `vision_tx_max_hz` 限制。
两个超时都使用本机相机采集时间与 `steady_clock`，不比较 MCU 时间戳。
`input_timeout_ms` 限制处理延迟和相机停更；`observation_timeout_ms` 限制
Tracker 在 `temp_lost` 状态下仅预测而无新观测的时长。

仅 `GimbalMode::AUTO_AIM` 运行自瞄控制，其余模式发送不控制、不发射命令。
命令线程在模式退出时丢弃旧输入，重新进入须取得新帧；视觉跟踪保持连续。
无目标、输入过期、无效规划、退出时均重置瞄准状态；退出时先停止命令线程，
再销毁通信对象。发射条件为规划允许、`auto_fire` 开启、模式允许及输入有效；
没有云台实际到位判断。

将 `backend` 改为 `aimer` 并重启，可在同一实时相机链路比较旧瞄准器。
该分支只输出角度（速度/加速度为零），以有效瞄准点作为发射候选，再经过共同门控。
它不调用依赖实测 yaw 的旧 Shooter，因此不是旧版 Shooter 发射行为的完全复现。

```bash
./build/sentry configs/sentry.yaml --command-debug=true --foxglove=true
```

`--command-debug=true` 将命令快照发送到本机 Plotter UDP 端口 9870，默认关闭。
字段包括后端、状态、序号、规划/最终发射标志、参考角、命令角/速度/加速度、
锁板 ID、瞄准板 ID、输入年龄、观测年龄和规划耗时（ms）。
调试发送位于检测线程，避免网络/序列化直接阻塞命令线程。
这些是上位机提交给发送调度器的命令，不代表 MCU 已执行或云台已到位。

## 验证范围

```bash
cmake --build build --target sentry sentry_command_loop_test -j2
./build/sentry_command_loop_test configs/sentry.yaml
```

生命周期测试只检查无目标、输入过期、未来时间戳、模式切换、线程异常及退出停控。
不读取录像、不生成目标运动、不打开硬件，也不能据此评估命中率、目标跟踪或闭环性能。
实际表现应使用本机相机与电控联调数据检查；没有引入任何外部离线数据。
