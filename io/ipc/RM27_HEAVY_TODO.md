# rm27_heavy 共享内存 IPC 待完成任务

本目录（`io/ipc`）实现了 auto-aim（视觉进程）与 rm27_heavy（ROS 2 控制进程）之间的
POSIX 共享内存通信。**auto-aim 侧代码已实现并自测通过**，本文档列出 rm27_heavy 侧需要
完成的任务、协议约定与待确认问题。

参考实现（auto-aim 侧）：

- `io/ipc/ipc_layout.hpp`：共享内存布局与读写原语，**rm27_heavy 必须使用同一份头文件**
- `io/ipc/shared_memory.hpp/.cpp`：`shm_open` + `mmap` + `flock` 初始化
- `io/ipc/heavy_ipc.hpp/.cpp`：共享内存读写封装 `io::HeavyIPC`
- `io/ipc/heavy_gimbal.hpp/.cpp`：参照 `io::Gimbal` 的最终 IO 接口 `io::HeavyGimbal`
- `src/auto_aim_heavy_debug_mpc.cpp`：使用 `io::HeavyGimbal` 的自瞄调试程序（与 `auto_aim_debug_mpc.cpp` 一致）
- `tests/heavy_ipc_test.cpp`：视觉侧（`io::HeavyGimbal`）/ 模拟 heavy 侧测试程序

> 当前 auto-aim 主程序（`src/standard*.cpp` 等）仍使用 `io::Gimbal` / `io::CBoard` / `io::HeavyIMU`，
> 待 rm27_heavy 侧桥接完成后可替换为 `io::HeavyGimbal`；`auto_aim_heavy_debug_mpc.cpp` 已切到
> `io::HeavyGimbal`。其接口与 `io::Gimbal` 对齐：
>
> ```cpp
> io::HeavyGimbal gimbal;                 // 或 io::HeavyGimbal gimbal(config_path)
> Eigen::Quaterniond q = gimbal.q(camera_timestamp);  // 与 Gimbal::q 相同的插值语义
> auto mode = gimbal.mode();              // io::GimbalMode
> auto gs = gimbal.state();               // yaw/pitch 等为弧度（rad），与旧 Gimbal 的度不同
> auto fb = gimbal.feedback();            // 原始 HeavyFeedback（flags/detect_color/reset_tracker）
> gimbal.send(control, fire, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc);
> ```
>
> 配置 yaml 可用可选键 `heavy_shm` 覆盖共享内存名（默认 `/rm27_heavy_ipc`）。

---

## 0. 当前实车状态快照（2026-12-29 22:16，只读检查）

实车正在运行 `rm27_version1_heavy_model_moveit/launch/control.launch.py`（另有 `rm_ecat2can`、
`foxglove_bridge`）。以下为实测状态，用于明确工作边界与风险：

- **进程/节点**：`controller_manager`（`gimbal_controller`、`dock_controller`、`joint_state_broadcaster`、
  `mcknum_controller`、`chasis_pid_controller`、`chasis_power_controller`）、`rm_manager`、
  `remote_controller`、`dock_trajectory`、`gimbal_imu_plot`、`robot_state_publisher`、
  `foxglove_bridge`、`rm_ecat2can_master`。**没有视觉桥接节点，`/dev/shm/rm27_heavy_ipc` 不存在**。
- **硬件**：`gimbal_and_dock_hardware`、`chasis_hardware`、`gimbal_imu_control` 三个组件均 `active`，
  read/write 1 kHz；`gimbal_imu` 已导出全部 state interface。
- **云台当前处于中档稳姿（ChassisHold）**：
  - `/gimbal_controller/diagnostics`：`gimbal_state=5`、`imu_active=1`、`imu_healthy=1`、`unlocked=1`、
    `controlled_joint_count=2`、`input_timeout=0`；两轴 `controlled=1`、`joystick_input=0`。
  - `/remote_controller`：`dock_enabled=true`、`chassis_imu_hold=true`、`inhibit_middle_chassis=true`、
    `gimbal_motor_ready=true`、`dock_motor_ready=true`、`yaw_follow.enabled=true`
    （`center=-0.14744`、`direction=-1`）。`remote_control.cut=1`、摇杆居中、无按键。
  - `cut=1` 下 `remote_controller` 强制 `CHASSIS` 模式并请求稳姿：持续发布
    `/gimbal_controller/request`（约 70 Hz，值为 1）、`/enable_gimbal=true`、`~/hold_input`（约 70 Hz），
    同时 `inhibit_middle_chassis=true` 抑制手动底盘速度，`KEYL` 可切换偏航跟随。
    因此视觉控制不能直接复用/抢占 `request`、`enable_gimbal`、`hold_input` 这几个话题。
  - 当前 `gimbal_controller` 参数：`imu.enabled=true`、`imu.chassis_only=true`、`imu.sensor=gimbal_imu`、
    `imu.yaw.sign=imu.pitch.sign=1.0`、`imu.up_pitch=0.5`、`imu.max_dt=0.005`。
    实车增益已被在线调整且 `pid_bank_b=true`（例如 `imu.yaw.positionpid.kp=100`、
    `imu.pitch.positionpid.kp=25`、`imu.pitch.speedpid.kp=8`），与仓库 YAML 初始值不同；
    新代码不要假设静态默认增益，应沿用控制器当前参数/`Tuning`。
- **IMU**：`gimbal_imu` 1 kHz 有效（`quat_valid=1`、`gyro_valid=1`、`bias_ready=1`、`sensor_fault=0`），
  `accel/euler` 关闭（值为 0，`accel_valid=euler_valid=0`）；`/gimbal_controller/imu_plot` 20 Hz 发布
  `[yaw, pitch, yaw_rate, pitch_rate]`。
  - **惯性角与关节编码器角不同**：同一时刻 diagnostics 中 yaw 关节 `state_position≈-0.411 rad`，
    而 `Inertial::angle`（`imu_angle`）约 `0.054 rad`；pitch 关节约 `0.360 rad`，`imu_angle` 约 `0.143 rad`
    （IMU 安装方向/零位与关节坐标存在偏差）。旧 `GimbalToVision` 的 `yaw/pitch` 是供视觉对照
    `plan.yaw/pitch` 用的角度，因此 `HeavyFeedback.yaw/pitch` 应按惯性角 `Inertial::angle` 填写——
    若填关节编码器角，视觉侧 `gimbal_yaw/gimbal_pitch` 与 `plan`/`eulers(q)` 无法对比。
- **裁判系统**：`referee_port_status=true`、`image_port_status=true`；`/rm_manager/all_messages` 约 22 Hz。
  实测 5 s 内 cmd_id 分布：`0x0201`（17 B）14 次、`0x0202`（14 B）14 次、`0x0203`（12 B）1 次、
  `0x0206`（1 B）3 次；`/rm_manager/buffer_heat` 约 9.8 Hz 且值正常
  （实测 `buffer_energy=60, heat_17mm=0, heat_42mm=0`）。
  - `0x0201` 载荷 17 B，但 `rm_manager` 的 `RobotStatusData` 期望 13 B，被 `_validate_payload_size`
    丢弃，`/rm_manager/robot_status` 无输出。
  - `/rm_manager/shoot_data`（0x0207）采样期间未出现数据；`/rm_manager/game_status`、`robot_hp`、
    `ammo_allowance` 等 typed topic 同样未见输出。
  - 结论：**当前无法从裁判系统获得弹速 `shoot_speed`/`initial_velocity`**，`bullet_speed` 需配置回退值
    或先修 `rm_manager` 的协议映射（参考 `rm27_heavy_docs/RoboMaster 2027 ... V1.0.0.pdf`）。
- **发射机构**：控制器与硬件命令接口中没有 shooter/摩擦轮/拨弹盘；`kControlFire` 目前无法执行，
  `bullet_count` 无来源。

---

## 1. 协议摘要

- 共享内存对象：`/rm27_heavy_ipc`（即 `/dev/shm/rm27_heavy_ipc`，默认名，可用构造函数 `shm_name` 覆盖）
- 布局：`io::ipc::SharedBlock`（`magic = 0x524D3237` "RM27"，`version = 1`，当前 `sizeof = 512`）
- 两个单写者快照通道（双缓冲 + 每 slot seqlock，读端无锁，写端必须只有**一个进程/线程**）：
  - `vision_command`：视觉 → rm27_heavy，载荷 `io::ipc::VisionCommand`（64 字节）
  - `heavy_feedback`：rm27_heavy → 视觉，载荷 `io::ipc::HeavyFeedback`（96 字节）
- 时间戳：`stamp_ns` 为 `CLOCK_MONOTONIC` 纳秒（`std::chrono::steady_clock`），两进程在同一台
  机器上可直接比较；**不要使用 ROS 默认的 system time（`clock->now()`）**。
- 权限与生命周期：`shm_open(O_RDWR|O_CREAT, 0660)`，双方都可以先启动；`flock` 串行化首次初始化。
  如果 `magic / version / size` 不匹配会就地重建并清空整块内存（旧数据作废）。修改协议字段必须
  同步两侧并提升 `kVersion`。
- 残留清理：异常退出后可用 `rm /dev/shm/rm27_heavy_ipc` 或 `io::ipc::SharedMemory::unlink()`。
- 两进程需用同一用户（或同组且有读写权限）运行，否则 `shm_open` 会返回 `EACCES`。

### 1.1 `VisionCommand`（视觉 → rm27_heavy）

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `stamp_ns` | `uint64_t` | `CLOCK_MONOTONIC`，命令生成时间 |
| `sequence` | `uint32_t` | 视觉命令递增序号，0 表示尚未发送 |
| `mode` | `CommandMode` (`uint8_t`) | `kRelease=0` 释放控制；`kControl=1` 控制云台；`kControlFire=2` 控制并开火 |
| `yaw` | `float` | 惯性系绝对目标 yaw，rad（与 `gimbal_imu` 的 ZYX 欧拉角同系） |
| `yaw_vel` | `float` | 目标 yaw 角速度前馈，rad/s，可为 0 |
| `yaw_acc` | `float` | 目标 yaw 角加速度前馈，rad/s²，可为 0 |
| `pitch` | `float` | 惯性系绝对目标 pitch，rad |
| `pitch_vel` | `float` | 目标 pitch 角速度前馈，rad/s |
| `pitch_acc` | `float` | 目标 pitch 角加速度前馈，rad/s² |
| `horizon_distance` | `float` | 预留（无人机），当前为 0 |
| `reserved0[3]` / `reserved1` / `reserved2[4]` | - | 预留，保持为 0 |

语义：`mode == kRelease` 时 rm27_heavy **必须忽略** `yaw/pitch` 并释放视觉控制；
`stamp_ns` 超时（建议 50~100 ms）时同样视为释放。

### 1.2 `HeavyFeedback`（rm27_heavy → 视觉）

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `stamp_ns` | `uint64_t` | `CLOCK_MONOTONIC`，采样时间 |
| `sequence` | `uint32_t` | 反馈递增序号 |
| `flags` | `uint8_t` | bit0 `kFlagImuValid`、bit1 `kFlagGyroValid`、bit2 `kFlagGimbalControlled` |
| `mode` | `GimbalMode` (`uint8_t`) | 操作手模式：0 idle、1 auto_aim、2 small_buff、3 big_buff |
| `detect_color` | `uint8_t` | 0 红方、1 蓝方 |
| `reset_tracker` | `uint8_t` | 1 表示请求视觉重置 tracker |
| `quaternion[4]` | `float` | `w, x, y, z`，云台 BMI270（`gimbal_imu`）姿态 |
| `gyro[3]` | `float` | IMU 机体角速度，rad/s |
| `yaw` / `yaw_vel` | `float` | 云台惯性角 / 角速度，rad、rad/s（`Inertial::angle`，即 diagnostics 的 `imu_angle`/`imu_rate`；**不要填关节编码器角**，见 §0） |
| `pitch` / `pitch_vel` | `float` | 云台惯性 pitch / 角速度，rad、rad/s（同上） |
| `bullet_speed` | `float` | 弹速，m/s；当前 `/rm_manager/shoot_data` 无数据，需回退配置（如 23 m/s）或先修 `rm_manager` |
| `bullet_count` | `uint16_t` | 累计发射数（当前无发射机构/计数来源，先填 0） |
| `reserved0` / `reserved1[7]` | - | 预留，保持为 0；使用前升级 `kVersion` |

最小可用实现：填好 `stamp_ns`、`sequence`、`quaternion`、`flags`、`mode`、
`yaw/yaw_vel/pitch/pitch_vel`（取惯性角）、`bullet_speed`（回退值），其余先填 0；
但 `quaternion` 必须是有效的单位四元数，否则视觉侧会丢弃该样本。
> 注：`ipc_layout.hpp` 中当前注释把 `yaw/pitch` 写作“关节角”，实现时请以本节为准（惯性角），
> 待双方确认后同步修改 layout 注释并升级版本说明。

### 1.3 heavy 侧参考用法

```cpp
#include "io/ipc/shared_memory.hpp"  // 与 auto-aim 使用同一份 ipc_layout.hpp

io::ipc::SharedMemory shm;  // 默认 /rm27_heavy_ipc

// 写反馈（单线程）
io::ipc::HeavyFeedback fb{};
fb.stamp_ns = io::ipc::monotonic_now_ns();
fb.sequence = ++seq;
fb.flags = io::ipc::kFlagImuValid | io::ipc::kFlagGyroValid | io::ipc::kFlagGimbalControlled;
fb.mode = io::ipc::GimbalMode::kAutoAim;
fb.quaternion[0] = q.w(); /* x, y, z ... */
fb.bullet_speed = 23.0F;
shm.get()->heavy_feedback.publish(fb);

// 读命令（按需轮询或独立线程）
io::ipc::VisionCommand cmd;
if (shm.get()->vision_command.read(cmd)) {
    const uint64_t now = io::ipc::monotonic_now_ns();
    const bool stale = cmd.stamp_ns == 0 || now < cmd.stamp_ns || now - cmd.stamp_ns > 100'000'000ULL;
    if (!stale && cmd.mode != io::ipc::CommandMode::kRelease) {
        // 交给云台控制器
    }
}
```

---

## 2. rm27_heavy 侧待完成任务

### 2.1 接入协议布局

- [ ] 将 `io/ipc/ipc_layout.hpp` 同步到 rm27_heavy（直接拷贝到新包或公共 include 目录；不要改字段顺序/类型，
      两边已有 `static_assert` 检查 `sizeof`）。如用子模块共享，注意保持同一 `kVersion`。
- [ ] 建议把 `shared_memory.cpp` 的创建/初始化逻辑一并移植（或直接拷贝），保证两侧初始化规则一致。
- [ ] 确认运行用户/组：默认权限 0660；若视觉与 rm27_heavy 不同用户，需要把两者加入同一组或调整权限。
      为测试方便可支持参数修改 shm 名称（默认 `/rm27_heavy_ipc`）。

### 2.2 新建视觉桥接节点（heavy 侧，核心）

现有 rm27_heavy 没有视觉通信节点。建议新建 ROS 2 包（例如 `rm27_vision_bridge`，放在
`pnx_ros2_control_template/RMController/core/application/` 或 `RMManager/core/`，按仓库归属选择），
职责：

**写 `heavy_feedback`：**

- [ ] 姿态与角速度：读取 `gimbal_imu` 的 `orientation.w/x/y/z`、`angular_velocity.x/y/z`、
      `quat_valid`、`gyro_valid`、`sensor_fault` 等状态接口。
      - 当前 `gimbal_imu` 是 `RM_IMU_BMI270` 插件（`can3`，`RM_IMU_BMI270`，见
        `RMHardwearInterface/core/rm_imu_bmi270/config/gimbal_imu.ros2_control.xacro`），
        `enable_gyro=true`、`enable_quaternion=true`、`enable_accel=false`、`enable_euler=false`、
        `publish_tf=false`、`debug=false`。
      - 数据可从 ros2_control state interface 直接读取，或订阅 `/dynamic_joint_states`
        （`joint_state_broadcaster` 1 kHz；其中 `joint_names` 里的 `gimbal_imu` 项包含上述接口）。
      - 若希望直接用标准 `sensor_msgs/Imu`，可在 xacro 中把 `debug` 设为 `true`，插件会发布
        `/gimbal_imu/debug/imu`（当前未开启；开启后仍需自己写共享内存）。
      - 映射 `flags`：`kFlagImuValid` = `quat_valid` 且 `sensor_fault == 0`；`kFlagGyroValid` = `gyro_valid`。
- [ ] 云台角度/角速度：**填惯性角** `Inertial::angle` / `Inertial::rate`（即
      `/gimbal_controller/diagnostics` 的 `imu_angle`/`imu_rate`，或使用相同 `Inertial::decode` 公式由
      `gimbal_imu` 四元数与 `gyro` 计算），不要填 `yaw_joint`/`pitch_joint` 编码器角——实车两者差很多
      （见 §0，yaw 关节 -0.411 rad vs `imu_angle` 0.054 rad）。注意应用 `imu.yaw.sign`/`imu.pitch.sign`
      （当前实车均为 1.0），并确认与视觉 `plan.yaw/pitch` 的符号（pitch 是否取反）一致。
      关节状态如诊断需要可另加字段/通过 `reserved`（需升 `kVersion`），不要占用 `yaw/pitch`。
- [ ] 弹速 `bullet_speed`：当前 `/rm_manager/shoot_data`（0x0207）**无实时数据**，`/rm_manager/robot_status`
      也因 0x0201 载荷长度不匹配被丢弃（见 §0）；而 `/rm_manager/buffer_heat`（0x0202）正常（~9.8 Hz）。
      近期先使用配置回退值（如 23 m/s）；同时修复/确认 `rm_manager` 对 2027 协议 0x0207（`shoot_speed`/
      `initial_velocity`）及 0x0201 的解析，修复后再切回实测弹速。
- [ ] `bullet_count`：实车 controllers/硬件接口中均无 shooter/摩擦轮/拨弹盘与计数来源，先填 0
      （视觉 `auto_aim_debug_mpc` 会用其变化判断是否开火）；如需真实开火/计数，需新增发射机构控制与计数。
- [ ] `mode` / `detect_color` / `reset_tracker`：当前实车 `remote_controller` 工作在中档稳姿
      （`cut=1`、`chassis_imu_hold=true`、`yaw_follow=true`，`control_source_switch_list` 只有遥控/键鼠），
      没有“自瞄/小符/大符”模式、红蓝方、重置跟踪器的来源。需要定义并接入（例如 `remote_controller`
      增按键/组合键或档位，或从 `rm_manager` 裁判系统解析），并与中档稳姿/偏航跟随互斥。
- [ ] `kFlagGimbalControlled`：当前云台由 `ChassisHold` 手动稳姿控制，并非视觉控制，必须置 0；
      仅当视觉模式真正激活且 IMU 有效时置 1。`kFlagImuValid`/`kFlagGyroValid` 按实车 `quat_valid`/
      `gyro_valid`/`sensor_fault` 置位。

**读 `vision_command`：**

- [ ] 独立线程按 ≥ 1 kHz 读取（或按云台控制周期），检查 `stamp_ns` 时效（建议超时 50~100 ms）
      和 `mode == kRelease`；超时或释放必须立即让云台退出视觉控制。
- [ ] 把命令交给云台控制器（见 2.3）；不要直接驱动 CAN 设备，避免绕过控制器限位/实时保护。

### 2.3 云台控制器：新增视觉控制模式（核心）

当前 `rm27_gimbal_controller`（`RMController/core/application/rm27_gimbal_controller`）只有摇杆式
`~/input` / `~/hold_input`（`geometry_msgs/Twist`）与 `~/request` 模式，没有“视觉绝对目标角”输入。
实车当前状态（§0）下的具体现状：

- 实车正运行在 `ChassisHold`（diagnostics `gimbal_state=5`），由 `remote_controller` 在 `cut=1` 下
  持续发布 `~/request=1`（~70 Hz）、`/enable_gimbal=true`、`~/hold_input`（~70 Hz）。
- 订阅：`/enable_gimbal`（Bool）、`~/request`（UInt8：1 = ChassisHold 稳姿，2 = 正常手动，其他/超时 = Disable）、
  `~/input`（Twist.angular.z / angular.y，作为摇杆量）、`~/hold_input`、`/dock_controller/stage`。
- `imu.enabled=true`、`imu.chassis_only=true`、`imu.sensor=gimbal_imu`，`ChassisHold` 下由 `Inertial`
  惯性闭环从 IMU ZYX 欧拉角（`imu.yaw.sign=1`、`imu.pitch.sign=1`）计算 `angle/rate`，经 PID 输出
  `torque_ff`；摇杆只用于增量更新 `target`。
- `remote_controller` 的 `yaw_follow` 订阅 `/gimbal_controller/diagnostics` 并要求 `gimbal_state==5`、
  `follow_ready==1` 等（`RMManager/core/remote_controller/src/remote_controller.cpp`）。新增 `Motion::Mode`
  时**必须追加在 `ChassisHold` 之后**（保持数值 5 不变，避免诊断/跟随误判）；视觉模式激活时 `follow_ready`
  应为 0 以自动退出偏航跟随。
- 关节软限位 yaw ∈ [-4.43, 0.85] rad、pitch ∈ [-0.02, 0.60] rad；`Inertial::control` 已有 yaw wrap、
  限位防护、积分抗饱和、IMU 异常清零等逻辑。当前实车增益在线调过（`pid_bank_b=true`、`yaw position kp=100`、
  `pitch position kp=25` 等），应通过现有 `Tuning`/参数读取，不要硬编码 YAML 默认值。

待完成：

- [ ] 新增视觉控制模式（例如在 `Motion::Mode` 末尾追加 `Vision`，或独立控制器接口/话题，由桥接节点发布），
      输入惯性系绝对目标 `yaw/pitch` 以及前馈 `yaw_vel/pitch_vel`（`yaw_acc/pitch_acc` 可先忽略）。
      建议直接复用 `Inertial` 闭环：把目标写入 `motion_.target`，角度环/速度环沿用现有 `Tuning`/PID；
      若需要速度前馈，需在 `Inertial::control` 增加前馈项并重新整定。
- [ ] 坐标系与符号核对：视觉发送的 `yaw/pitch` 采用与 `gimbal_imu` 四元数一致的 ZYX 欧拉角
      （`tools::eulers(q, 2, 1, 0)`，pitch 上界 ±π/2；`Inertial::decode` 的公式为
      `pitch = asin(2(wy - zx))`、`yaw = atan2(2(wz + xy), 1 - 2(yy + zz))`）。
      需实车核对与 `imu.yaw.sign` / `imu.pitch.sign`（当前均为 1.0）、IMU 安装偏置、关节零点、yaw 缠绕方向，
      以及 `auto_aim_heavy_debug_mpc.cpp` 中 `state().pitch` 的取反符号是否与 `plan.pitch` 一致。
- [ ] 模式仲裁与使能：当前 `remote_controller` 在中档（cut=1）独占 `/gimbal_controller/request`、
      `/enable_gimbal`、`~/hold_input`（并支持 `KEYL` 偏航跟随）。视觉模式必须设计独立的进入/退出通路
      （例如新 request 值/新话题 + 遥控器按键确认），不能与 `remote_controller` 抢同一话题；
      进入前确认摇杆回中/解锁，视觉超时、`kRelease`、IMU 失效或退出中档时必须自动释放并交回稳姿/手动安全态。
- [ ] 实时安全：`update()` 中不得阻塞读共享内存；由桥接节点读 shm 后通过 realtime buffer / 话题交给控制器，
      沿用 `max_dt`、限位、力矩限幅和故障清零。
- [ ] 如果 `kControlFire` 需要真正开火：当前实车 controllers 与硬件命令接口中均**未见 shooter / 摩擦轮 /
      拨弹盘控制器**，需新增发射控制（CAN 设备、裁判系统热量/弹丸限制、发射计数 `bullet_count`）
      或将 `fire` 位先忽略，并在协议/文档中明确。

### 2.4 启动与配置

- [ ] 在 rm27_heavy 的 launch（`rm27_version1_heavy_model_moveit/launch/control.launch.py` 或独立 launch）
      中加入桥接节点；参数至少包含：`shm_name`、`feedback_rate_hz`、`command_timeout_ms`、
      `vision_control_enable`。
      当前整车启动命令为 `ros2 launch rm27_version1_heavy_model_moveit control.launch.py`
      （`use_gimbal_imu` 默认 true，`gimbal_imu` 已 active），桥接节点可在 `gimbal_spawner` 成功后启动，
      也可独立 launch 便于只调桥接。
- [ ] 与现有 `gimbal_imu` / `gimbal_controller` / `remote_controller` 同时启动时的顺序无关（双方均可先创建 shm）。
- [ ] 记录/诊断：桥接节点可通过标准 ROS 日志或 diagnostics 报告 shm 初始化、命令超时、视觉断流。
- [ ] 注意 rm27_heavy 为独立 colcon 工作区（当前 `remote_controller` 正在改动并重新 `colcon build
      --symlink-install`）；修改 `RMManager`/`RMController` 子模块后需同步 rebuild 并重启 launch。

### 2.5 测试与验收

- [ ] 协议一致性单元测试：两侧 `sizeof(VisionCommand)==64`、`sizeof(HeavyFeedback)==96`、
      `magic/version` 一致；跨进程并发读写下无 torn read（seqlock 回读校验）。
- [ ] 联调测试（当前 `/dev/shm/rm27_heavy_ipc` 尚不存在，按顺序验证）：
      1. 仅启动 rm27_heavy 桥接节点（视觉未启动），确认 `/dev/shm/rm27_heavy_ipc` 创建且持续写反馈不报错；
      2. auto-aim 侧运行 `./build/heavy_ipc_test` 或 `./build/heavy_ipc_test --send`，确认视觉能读到
         正确四元数、惯性角、弹速回退值、模式与时间戳，延迟正常；
      3. heavy 侧写一个模拟器或用 auto-aim 的 `./build/heavy_ipc_test --sim` 验证 heavy 读命令/超时释放；
      4. 接入真实 rm27_heavy：支撑/禁发射条件下运行 `./build/auto_aim_heavy_debug_mpc configs/standard3.yaml`，
         验证命令方向、软限位、超时释放、模式切换、与 `/dynamic_joint_states`/`imu_plot` 的 IMU 一致性。
- [ ] 安全验收：视觉进程被 `kill -9`、暂停或未启动时，rm27_heavy 必须在超时内释放视觉控制；
      恢复后能重新进入，不得让旧目标持续驱动电机。

### 2.6 建议实施顺序（最小闭环）

1. 新建桥接节点：只写 `heavy_feedback`（gimbal_imu 四元数/角速度、`Inertial::angle` 惯性角、
   `bullet_speed` 回退值、`mode`/`flags`），读 `vision_command` 仅打日志/判定超时；验证 auto-aim
   能稳定读取（此时不改动云台控制，不影响当前 ChassisHold）。
2. 在 `gimbal_controller` 中新增 Vision 模式（`Motion::Mode` 末尾追加）和独立输入通路，接入
   `Inertial` 目标/前馈；桥接节点把 `vision_command` 转发给该通路；先在支撑/低力矩条件下联调。
3. 与 `remote_controller` 对齐视觉模式开关、退出/超时安全、与 `ChassisHold`/`yaw_follow` 的互斥。
4. 修复/确认 `rm_manager` 的 0x0201（robot_status）与 0x0207（shoot_data）解析后再接入实测弹速；
   发射机构与 `bullet_count` 如需要再立项。

---

## 3. 待确认问题

1. **反馈/命令坐标系与字段语义**：命令 `yaw/pitch` 约定为惯性系绝对目标角（与 `gimbal_imu` ZYX 欧拉角同系）。
   反馈 `yaw/pitch` 实车测得 `imu_angle` 与关节编码器角差异明显（yaw 0.054 vs -0.411 rad；
   pitch 0.143 vs 0.360 rad），建议反馈填 `Inertial::angle`（非关节角）。请确认是否按此约定，并确认
   pitch 符号（`auto_aim_heavy_debug_mpc.cpp` 当前对 `gs.pitch` 取反）与 yaw 零点/缠绕范围。
2. **操作手模式与仲裁**：`mode`（自瞄/小符/大符）、`detect_color`、`reset_tracker` 由谁产生？
   当前 `remote_controller` 在 `cut=1` 下独占中档稳姿与 `yaw_follow`（`KEYL`），视觉模式开关建议用哪个按键/
   档位，退出/超时后回到 `ChassisHold` 还是手动？`detect_color` 是沿用视觉 yaml 的 `enemy_color` 还是由电控下发？
3. **弹速与弹丸**：当前 `/rm_manager/shoot_data`（0x0207）无数据、`robot_status` 因 0x0201 17B≠13B 被丢弃，
   是否先修 `rm_manager`（2027 协议）/还是先固定回退弹速（如 23 m/s）？
   `bullet_count` 口径（累计发射数、上电重置还是裁判系统弹量）如何定义？开火由谁执行、如何限热/限弹？
4. **反馈扩展**：是否需要把热量/缓冲能量（`/rm_manager/buffer_heat` 可用，实测 heat=0、buffer_energy=60）、
   允许弹丸、shoot 执行状态、CAN/硬件时间戳放进 `reserved` 字段（需升 `kVersion`）？
5. **共享内存命名与权限**：是否按机器人/队伍区分 shm 名称；运行用户/组是否与视觉一致（当前默认 0660）。
6. **命令频率与超时**：视觉发送频率（当前 auto-aim 主循环约 50~100 Hz）、heavy 侧超时阈值（建议 50~100 ms）
   与视觉标定/规划更新的对齐；`auto_aim_heavy_debug_mpc` 每 10 ms 规划发送一次。
7. **速度/加速度前馈**：`rm27_gimbal_controller` 当前 `Inertial` 闭环只有 PID（无速度前馈），
   是否要增加前馈以及如何整定；当前实车在线增益/bank B 值是否需要作为视觉模式初值。
