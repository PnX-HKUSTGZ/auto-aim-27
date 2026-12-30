# sentry 同步 MPC 链路

`sentry` 使用实时相机输入，链路为：

```text
Camera + 原有姿态变换 → YOLO → Decider → Tracker / Target（Solver）
    → Planner（MPC）→ 原 Shooter 检查 → 原有 Gimbal 发送调度
```

主循环沿用移植前的逐帧执行方式：本帧跟踪结果直接交给 Planner，计算一次命令并提交。
检测、跟踪和命令提交均不按 `GimbalMode` 开关；ROS2 与 Foxglove 继续在同一主循环发布。
Planner 替代原 Aimer 的瞄准求解，并输出角度、角速度与角加速度。

## Shooter 接入

Planner 的 `fire` 作为发射候选，交给原 Shooter。Shooter 继续使用原来的
`auto_fire`、距离对应的容差、前后命令 yaw 变化和实际 yaw 跟随误差检查；
原先的 `Aimer::debug_aim_point.valid` 输入替换为 Planner 的发射候选。
即使 Planner 暂不允许发射，也调用 Shooter，以保持其上一条命令的更新语义。

跟随误差的姿态来源保持为 `gimbal.q(timestamp)` 经原 Solver 换基后得到的欧拉角，
没有改用最新串口 yaw，也没有增加时间戳同步机制或 pitch 跟随误差检查。
yaw/pitch、角速度、角加速度沿用当前仓库坐标约定，发送端不额外取反。
其他主程序仍可使用原来的 `Shooter::shoot(command, aimer, ...)` 接口。

## 配置和运行

使用 `configs/sentry.yaml` 中现有的 Planner 和 Shooter 参数。
命令生成频率随图像处理速度变化；串口仍使用原有调度、`vision_tx_max_hz` 和看门狗。
无目标时传给 Planner 空目标，使用其自身的重置和不控制输出。

此前添加的独立命令线程、模式门控、两项 100 ms 输入/观测超时、
弹速前置拒绝、后端选择及 `--command-debug` 已移除。
Planner 自身的弹速处理、求解检查和状态管理保持其已有实现。

```bash
./build/sentry configs/sentry.yaml --foxglove=true
```

## 验证范围

```bash
cmake --build build --target sentry sentry_bp -j2
./build/sentry --help
```

`sentry_bp` 的构建用于检查原 Shooter 调用接口仍兼容。
构建和帮助入口检查不能证明实机表现；实际表现须使用本机相机与电控联调验证。
本次没有引入或使用外部离线数据，也未生成目标运动数据。
