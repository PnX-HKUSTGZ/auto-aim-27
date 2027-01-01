# 相机、云台与 IMU 标定流程

本文说明本仓库全部标定程序的执行顺序、命令行参数、输入输出，以及每一步需要修改的
YAML 配置。所有命令均从项目根目录运行。

## 1. 标定结果及坐标约定

完整几何标定会得到以下五项配置参数：

| 参数                 | 含义                                           | 单位 | 是否固定               |
| -------------------- | ---------------------------------------------- | ---- | ---------------------- |
| `R_gimbal2imubody` | 同一向量从云台坐标表达转换到 IMU-body 坐标表达 | 无   | 固定                   |
| `camera_matrix`    | 相机内参矩阵                                   | 像素 | 固定，但依赖图像分辨率 |
| `distort_coeffs`   | `[k1, k2, p1, p2, k3]` 畸变参数              | 无   | 固定                   |
| `R_camera2gimbal`  | 相机坐标系到云台坐标系的旋转                   | 无   | 固定                   |
| `t_camera2gimbal`  | 相机原点在云台坐标系中的位置                   | 米   | 固定                   |

当前云台坐标系定义为：

```text
gimbal X：向右，也是 pitch 机械正轴
gimbal Y：向前，由 Y = Z × X 确定
gimbal Z：向上，也是 yaw 机械正轴
```

矩阵采用行主序写入 YAML：

```text
v_imubody = R_gimbal2imubody * v_gimbal
v_gimbal = R_camera2gimbal * v_camera + t_camera2gimbal
```

`R_gimbal2world` 不是固定标定量。运行时根据当前四元数逐帧计算：

```text
A = R_gimbal2imubody
R_gimbal2world(t) = A.transpose() * R(q(t)) * A
```

## 2. 程序与推荐顺序

```text
calibrate_gimbal_imu
        │
        └── R_gimbal2imubody
                    │
capture（内参图像） ──→ calibrate_camera
                              │
                    camera_matrix + distort_coeffs
                              │
capture（固定标定板、改变云台姿态）
                              │
                              ├── calibrate_handeye_vertical（推荐，需保证板竖直且需通过验收）
                              ├── calibrate_robotworld_handeye
                              └── calibrate_handeye
                                      │
                         R_camera2gimbal + t_camera2gimbal
```

| 可执行程序                       | 作用                                                  |     是否需要相机 | 是否需要 IMU 四元数 |
| -------------------------------- | ----------------------------------------------------- | ---------------: | ------------------: |
| `calibrate_gimbal_imu`         | 标定云台机械轴到 IMU-body 的旋转                      |               否 |                  是 |
| `capture`                      | 保存图像、按图像时间插值的四元数及采集时间戳元数据          |               是 |                  是 |
| `calibrate_camera`             | 标定相机内参和畸变                                    | 否，读取已有图片 |                  否 |
| `calibrate_handeye_vertical`   | 约束板姿态的手眼优化、像素误差验收及可选 yaw 漂移补偿 | 否，读取已有数据 | 是，读取 `.txt`；漂移补偿另需 `.json` |
| `calibrate_robotworld_handeye` | 标定相机到云台外参，并估计标定板世界位姿              | 否，读取已有数据 |   是，读取 `.txt` |
| `calibrate_handeye`            | 只标定相机到云台外参                                  | 否，读取已有数据 |   是，读取 `.txt` |
| `split_video`                  | 同步裁剪 `.avi` 与姿态 `.txt`，不是正常标定主流程 |               否 |                  否 |

三个手眼程序是替代关系，不需要依次运行。标定板相对世界系竖直，或其 pitch/roll 已知时，
优先使用 `calibrate_handeye_vertical`；板姿态未知时可使用联合 Robot-World/Hand-Eye。
旧的两个程序没有新程序验收环节，不保证标定精度。

## 3. 配置文件的分工

建议区分两类配置。

### 3.1 `calibrate_gimbal_imu` 使用的配置

该程序本质上只需要 YAML 中的串口和波特率：

```yaml
com_port: "/dev/ttyACM0"
baud_rate: 115200  # 可省略，默认115200
```

`baud_rate` 可以省略，默认值是 `115200`。通常直接传入当前机器人的配置文件即可；程序
不会读取其中已有的 `R_gimbal2imubody`，也不会打开相机。

### 3.2 相机标定配置

相机内参与手眼标定统一使用仓库已有的 `configs/calibration.yaml`，其中需要包含：

```yaml
# 对称圆点阵列：列数、行数、相邻圆心距离
pattern_cols: 7
pattern_rows: 7
center_distance_mm: 30

# 海康相机
camera_name: "hikrobot"
exposure_ms: 6
gain: 16.0
vid_pid: "2bdf:0001"

# 若为迈德威视，使用以下相机字段
# camera_name: "mindvision"
# exposure_ms: 6
# gamma: 0.5
# vid_pid: "f622:d13a"

# capture 同时读取四元数所需的串口字段
com_port: "/dev/ttyACM0"
baud_rate: 115200

# 第一步标定后写入
R_gimbal2imubody: [1, 0, 0, 0, 1, 0, 0, 0, 1]

# 相机内参标定后写入
camera_matrix: [1, 0, 0, 0, 1, 0, 0, 0, 1]
distort_coeffs: [0, 0, 0, 0, 0]
```

标定过程中直接修改 `configs/calibration.yaml` 中的占位值。全部标定完成后，再将最终
参数复制到对应机器人的实际运行配置。程序默认向终端打印结果；新竖直板手眼程序还可
通过 `--output` 保存到一个新 YAML 文件。不会自动更新机器人运行配置。

## 4. 编译标定程序

单独编译标定程序：

```bash
cmake -S . -B build -DSENTRY_AIM_ONLY=ON
cmake --build build --target \
  calibrate_gimbal_imu capture calibrate_camera \
  calibrate_handeye_vertical calibrate_handeye calibrate_robotworld_handeye \
  split_video -j4
```

顶层工程仍要求 README 中列出的 OpenCV、Ceres、g2o、Sophus、OpenVINO 等依赖。

## 5. 第一步：标定 `R_gimbal2imubody`

关闭所有占用同一串口的自瞄程序，确保云台可以安全转动。传入的 YAML 只要包含
`com_port` 和可选的 `baud_rate` 即可。例如哨兵使用：

```bash
./build/calibrate_gimbal_imu configs/sentry.yaml
```

步兵使用：

```bash
./build/calibrate_gimbal_imu configs/standard3.yaml
```

程序先后采集两段单轴运动：

1. yaw 就是左右转头：保持 pitch 不动，让云台水平转动，建议平稳向左转至少 25°；
2. pitch 就是上下抬头/低头：保持 yaw 不动，建议平稳向上抬至少 25°；
3. 每个阶段按终端提示用 Enter 开始和结束。

不要快速左右或上下来回晃动。反馈角有效时，向相反方向转也能完成拟合；上述推荐方向
同时符合本仓库的正方向约定：yaw 正方向为向左，pitch 正方向为向上。程序会将协议中
方向相反的 pitch 反馈转换为视觉/云台坐标约定，再确定机械轴正方向。

可选参数：

| 参数                   |    默认值 | 用途                                     |
| ---------------------- | --------: | ---------------------------------------- |
| `--min-angle-degree` |   `3.0` | 相对起始姿态小于此角度的样本不参与轴拟合 |
| `--min-total-degree` |  `25.0` | 每根机械轴必须达到的最小运动范围         |
| `--self-test=true`   | `false` | 不打开串口，使用模拟数据验证拟合算法     |

无硬件自检：

```bash
./build/calibrate_gimbal_imu --self-test=true
```

结果质量建议满足：

```text
运动范围           >= 25°
轴拟合残差 RMS     < 2°
反馈相关性         > 0.95
两轴原始夹角       接近 90°
det(R)             接近 +1
||R^T R-I||        接近 0
```

旋转矩阵元素不要求严格等于 `0`、`1` 或 `-1`。只有 IMU 与机械轴理想正交、安装方向
完全对齐时，它才是精确的带符号置换矩阵；实际结果通常只会接近该矩阵，并包含安装倾斜
和测量误差产生的小量。接近零的小量在重复标定时跨过零点、正负号变化是正常的，应重点
比较主元素、轴残差和两次矩阵的整体旋转差。

程序会同时输出：

```yaml
# 保留实际安装倾斜的连续标定结果
R_gimbal2imubody: [...]

# 在24个合法右手系轴对齐旋转中，与实测结果最近的一个
R_gimbal2imubody_ideal: [... 只包含0、1、-1 ...]
```

并打印两者的旋转差。`R_gimbal2imubody_ideal` 是便于辨认的输出标签，不是程序读取的
配置键。如果决定采用理想矩阵，应将它的九个数复制到配置中的 `R_gimbal2imubody`；
不要把两个键同时写进运行配置。通常实测结果稳定且残差合格时优先保留实测矩阵。

将输出的：

```yaml
R_gimbal2imubody: [... 9个数 ...]
```

同时写入：

1. `configs/calibration.yaml`；
2. 最终要运行的机器人配置。

该方法要求 IMU 固连在能够同时感受到 yaw 和 pitch 运动的云台刚体上。如果 IMU 只跟随
yaw、不跟随 pitch，就不存在一个能完整表示两轴姿态的固定 `R_gimbal2imubody`。

### 为什么新增了 `io::Gimbal::latest_orientation`

原有 `Gimbal::q(t)` 用于根据图像时间戳插值姿态，它会顺序消费历史队列，适合自瞄的
图像—姿态同步，但不适合交互式机械轴标定。队列积压时，它显示的可能是数秒前的姿态。

`calibrate_gimbal_imu` 需要：

- 当前最新四元数，而不是历史插值结果；
- 同一个 `0x5A` 数据包中的四元数、yaw 反馈和 pitch 反馈；
- 数据包序号，以免重复采样同一帧。

因此 `io::Gimbal` 增加了只读的 `latest_orientation()` 快照接口。它没有修改原有
`q(t)`、队列插值或自瞄调用路径，只为标定和诊断暴露最新有效数据。如果在标定程序中
重新实现串口解析，也能做到相同效果，但会复制 `0x5A` 布局、CRC、重连和线程逻辑。

## 6. 第二步：采集相机内参图像

准备与配置一致的对称圆点阵列。`pattern_cols` 和 `pattern_rows` 是圆心数量，
`center_distance_mm` 是相邻圆心距离，不是圆点直径。

同一轮标定的数据放在一个总目录下，内参与手眼数据分别放在两个子目录。该总目录已经
在 `.gitignore` 中排除：

```bash
mkdir -p assets/calibration_data/intrinsic \
  assets/calibration_data/handeye
```

运行：

```bash
./build/capture configs/calibration.yaml \
  --output-folder=assets/calibration_data/intrinsic
```

参数含义：

| 参数                         | 用途                                  |
| ---------------------------- | ------------------------------------- |
| 第一个位置参数               | 相机、串口和圆点板配置                |
| `--output-folder` / `-o` | 保存连续编号的 `N.jpg`、`N.txt` 和 `N.json`；默认 `assets/calibration_data/default` |

窗口中按 `s` 保存，按 `q` 退出。内参图像需要覆盖画面中心、四角、不同距离和不同倾角。
文件必须从 `1.jpg` 连续编号；不要复用残留旧文件的目录，因为读取程序遇到编号断点就会
停止，旧的尾部文件也可能混入本次结果。

每次保存生成三个同编号文件：

| 文件 | 内容 |
| --- | --- |
| `N.jpg` | 原始图像；圆心标记和欧拉角只显示在预览窗口，不写入图片 |
| `N.txt` | 按图像时间插值得到的四元数，顺序为 `w x y z` |
| `N.json` | 图像时间、IMU 插值区间、四元数、图像尺寸和采集配置等元数据 |

内参计算只使用 JPG。手眼标定使用 JPG/TXT，自动 yaw 漂移补偿还必须使用对应 JSON。
应保留整批三个文件及采集时的配置，不能用文件编号或文件修改时间补造旧数据的时间戳。

JSON 中的主要诊断字段：

| 字段 | 含义 |
| --- | --- |
| `image_time_steady_ns` | 图像的主机单调时钟时间，单位纳秒；漂移拟合使用此字段 |
| `imu_lower_time_steady_ns`、`imu_upper_time_steady_ns` | 四元数插值所用的两帧 IMU 主机时间 |
| `imu_interval_ms`、`interpolation_factor`、`extrapolated` | 插值区间、系数及是否使用外推 |
| `image_age_at_query_ms`、`query_wait_ms`、`image_age_at_save_ms` | 查询时图像年龄、查询等待时间和保存时图像年龄 |
| `quaternion_wxyz` | 与 TXT 配对的四元数 |
| `camera_matrix`、`distort_coeffs`、`R_gimbal2imubody` | 本次采集的几何配置快照 |

当前海康驱动使用图像到达主机后的时间，IMU 使用串口包头接收时间；这不是硬件曝光
同步。`extrapolated=false` 仅表示查询落在插值区间内，不能证明相机与 IMU 的设备延迟
已消除。`feedback_yaw_deg` / `feedback_pitch_deg` 字段目前直接保存协议原值，代码未
做单位转换，且该反馈快照不与图像严格同步；诊断时以实际电控协议为准。标定拟合使用
四元数，不使用这两个反馈角字段。

## 7. 第三步：计算相机内参和畸变

```bash
./build/calibrate_camera assets/calibration_data/intrinsic \
  --config-path=configs/calibration.yaml
```

参数含义：

| 参数                       | 用途                              |
| -------------------------- | --------------------------------- |
| 第一个位置参数             | 包含连续编号 `N.jpg` 的输入目录 |
| `--config-path` / `-c` | 读取圆点板行列数和圆心距离        |

程序逐张显示圆点检测结果，按任意键处理下一张。失败图片会被跳过。最终打印：

```yaml
# 重投影误差: ...px
camera_matrix: [... 9个数 ...]
distort_coeffs: [... 5个数 ...]
```

当前实现使用 `CALIB_FIX_K3`，因此第五个畸变参数 `k3` 固定为零。将两项结果写入
`configs/calibration.yaml`。最终确认后也要写入机器人实际运行配置。

内参严格依赖图像分辨率、镜头焦距和对焦状态；改变这些条件后必须重新标定。

## 8. 第四步：采集手眼标定数据

固定标定板和云台基座。哨兵采集时固定底盘与大 yaw，只运动装有相机和 IMU 的小
yaw/pitch；相机与 IMU 必须固连在同一运动刚体上。使用空的手眼数据子目录：

```bash
mkdir -p assets/calibration_data/handeye
./build/capture configs/calibration.yaml \
  --output-folder=assets/calibration_data/handeye
```

保持圆点板清晰可见，改变云台 yaw 和 pitch，停稳后保存多组姿态。两个轴都应有充分
的角度变化，不能只有单轴或很小范围的运动。建议采集 20～30 组，并穿插回到相近姿态，
方便检查航向漂移；自动漂移补偿至少需要 12 组成功检测的有效视图，两个交错子集也都
必须具备两轴运动。采集前先让 IMU 稳定，若静止时画面不动而 yaw 持续变化，应先排查
姿态输出。

使用竖直板程序时，默认要求板在四元数定义的世界系中 pitch/roll 均为零；仅把板贴在
竖直墙上不一定满足该条件，因为世界参考系也需要与该约束一致。已知的非零板角可通过
`--board-pitch` / `--board-roll` 指定。联合 Robot-World/Hand-Eye 使用相同板坐标轴
约定，但会估计完整板姿态，并不强制板竖直。

手眼数据统一使用 `assets/calibration_data/handeye`，配置统一使用
`configs/calibration.yaml`。每批重新采集前清空该目录中的旧 JPG/TXT/JSON；`capture`
每次启动都会从 `1` 编号，直接覆盖可能留下上一批的尾部文件，导致新旧数据混用。
采集后到标定完成前，保持配置中的内参、板参数和 IMU 换基与本批数据一致。
修改镜头、分辨率或对焦后重新标定内参，再重新采集手眼数据，避免旧图像与新内参混用。

## 9. 第五步：计算相机到云台外参

运行前，`configs/calibration.yaml` 必须已经包含正确的：

```yaml
R_gimbal2imubody: [...]
camera_matrix: [...]
distort_coeffs: [...]
```

### 9.1 竖直板约束手眼标定，推荐手眼标定程序

实现位于 `calibration/calibrate_handeye_vertical.cpp` 和
`calibration/handeye_vertical.cpp`。程序先用单帧 PnP 和 Hand-Eye 初始化，再直接最小化
所有圆心的像素重投影误差，联合优化相机外参、标定板 yaw 和世界位置；板 pitch/roll
保持命令行指定值。板坐标约定为 X 法线、Y 向左、Z 向上，旋转顺序为
`R_board2world = Rz(yaw) * Ry(pitch) * Rx(roll)`。

推荐命令（默认 3px 验收，超限时尝试自动 yaw 漂移补偿）：

```bash
./build/calibrate_handeye_vertical assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml \
  --no-display=true
```

程序默认读取 `assets/calibration_data/handeye` 和 `configs/calibration.yaml`，以上命令
使用这两个默认值。省略 `--no-display=true` 可逐张查看检测结果，按任意键继续。
`capture` 的默认输出目录仍为 `assets/calibration_data/default`，因此采集时需保留上面的
`--output-folder=assets/calibration_data/handeye`。

保存通过验收的候选外参，输出父目录需提前创建，文件名必须尚不存在：

```bash
mkdir -p assets/calibration_data/results
./build/calibrate_handeye_vertical --no-display=true \
  --output=assets/calibration_data/results/handeye_vertical_01.yaml
```

只检查原始姿态的拟合，禁用漂移补偿：

```bash
./build/calibrate_handeye_vertical assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml \
  --no-display=true --yaw-drift=off
```

按 6px 上限验收：

```bash
./build/calibrate_handeye_vertical assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml \
  --no-display=true --max-rms=6
```

`--max-rms` 改变验收门槛及自动补偿选择，不会直接降低误差。若低阶模型已通过 6px，
程序就可能停止尝试更高阶；需要 3px 结果时应保留默认门槛。

完整参数：

| 参数 | 默认值 | 含义 |
| --- | --- | --- |
| 第一个位置参数 | `assets/calibration_data/handeye` | 连续编号的 JPG/TXT 输入目录；漂移补偿另需同编号 JSON |
| `--config-path` / `-c` | `configs/calibration.yaml` | 圆点板、IMU 换基、相机内参和畸变配置 |
| `--board-pitch` | `0` | 已知板 pitch，单位度 |
| `--board-roll` | `0` | 已知板 roll，单位度 |
| `--no-display` | `false` | 是否跳过逐图确认窗口 |
| `--max-rms` | `3` | 像素 RMS 上限，必须为有限正数 |
| `--yaw-drift` | `auto` | 仅支持 `auto` 和 `off` |
| `--output` / `-o` | 空 | 可选新 YAML 路径；默认只打印，拒绝覆盖已有文件 |
| `--help` / `-h` | — | 打印参数说明 |

例如实测板 pitch 为 1°、roll 为 −0.5° 时，在命令中加入
`--board-pitch=1 --board-roll=-0.5`。这两个值是板在世界系中的已知姿态，不是相机安装
偏角；不要直接把 `Unconstrained initialization` 的诊断角度当作实测板角。

#### 自动 yaw 漂移补偿及验收

程序先拟合原始姿态，再额外放开板 pitch/roll 做诊断。只有两次拟合都收敛、两者 RMS
都超过门槛且 `--yaw-drift=auto` 时，才尝试时间 yaw 补偿。原始约束模型已经合格时，
不要求 JSON，也不进行漂移拟合。

补偿依次尝试一至四阶多项式，将本批首帧修正固定为零，并与相机外参共同优化。
输入 JSON 的 `image_time_steady_ns` 必须是严格递增的整数纳秒时间，图像尺寸、
四元数、板参数、内参、IMU 换基及记录的图像变换标志必须匹配。检测到
`offline_yaw_drift` 标记会拒绝再次补偿，需使用原始采集文件。

有效视图按加载顺序交错分成两组，每组只用自己的训练数据初始化和拟合，再预测另一组。
所选阶数必须同时满足全量、两组训练、两组留出 RMS 均不超过 `--max-rms`，并通过
收敛、可观测性及正深度检查；最后还会对补偿姿态重新运行竖直板标定并验收。
没有模型合格时退出码为 1，不输出标定 YAML。

该门槛针对各数据集的总体 RMS，并不要求每张图都低于门槛。程序打印的子集外参旋转/
平移差异是额外稳定性指标，当前没有独立的硬性验收阈值，也不是外参绝对误差界限。
交错留出验证只覆盖本批录制，应再用独立采集验证实际效果。

漂移拟合不修改输入 JPG/TXT/JSON。输出 YAML 包含 `R_gimbal2imubody`、
`R_camera2gimbal` 和以米为单位的 `t_camera2gimbal`，并在注释中记录误差和补偿信息。
它不是完整的相机/机器人运行配置，不包含内参与串口配置。时间漂移曲线仅用于本批
录制；相机外参不包含运行时 IMU 漂移补偿，不应将本次曲线复用于其他录制或上电周期。

#### 如何阅读误差和排查失败

| 日志或现象 | 含义与处理 |
| --- | --- |
| `Constrained reprojection RMS` | 使用固定板角和原始姿态的初值、优化后 RMS |
| `Unconstrained reprojection RMS` | 放开板角后的诊断 RMS；若明显改善，检查板角和世界参考 |
| `Yaw drift degree ... held-out ...` | 该阶数的全量拟合与两组留出误差；只看全量误差会漏掉过拟合 |
| `Final optimized reprojection RMS` | 自动补偿通过后重新标定的最终误差，不是原始四元数的误差 |
| `Worst views (... / single-view PnP RMS)` | 当前模型与单帧独立 PnP 的误差对比；若已补偿，前者是补偿后的模型 |
| `Yaw drift recovery needs capture timestamps` | 缺少 JSON；使用新版 `capture` 重新采集，或用 `--yaw-drift=off` 只做原始诊断 |
| `Capture/config mismatch` / `TXT/JSON quaternion mismatch` | 混用了配置或改过姿态，需恢复该批原始数据和匹配配置 |
| `Insufficient rotation excitation` | 有效视图或训练子集的两轴运动不足，需补采多样姿态 |
| `No yaw drift model passes ...` | 一至四阶都未通过验证；不能以单次拟合变小替代验收 |

单帧 PnP 很小、手眼误差却很大，说明每张图片能独立解释，但同一个固定外参无法解释
跨帧关系。应检查姿态来源、时间同步、基座/板是否移动，以及相机与 IMU 是否固连。
若固定板在相近画面下，视觉相对转角很小而四元数相对转角很大，固定安装偏角无法
消除该矛盾，应优先排查航向漂移或姿态参考变化。可先整机静止记录 60 秒，再做转动
回位记录，并对照电控原始陀螺、融合姿态、编码器和设备时间戳。

一次 26 组数据的实测示例：原始 RMS 为 8.056px，四阶补偿后为 2.128px，两组留出
为 2.908/2.612px，通过默认门槛；末帧修正为 0.658°，子集外参最大差为约 0.515°/
12.1mm。这表示该批补偿模型通过了像素验收，不表示原始 IMU 已无漂移或实机绝对精度
已经达到 2px。不同批次应使用各自的图像、姿态、时间戳和内参重新验证。

### 9.2 联合 Robot-World/Hand-Eye

```bash
./build/calibrate_robotworld_handeye assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml
```

它同时估计：

- `R_camera2gimbal`；
- `t_camera2gimbal`，单位米；
- 标定板到世界原点的水平距离；
- 标定板在世界系中的姿态。

### 9.3 普通 Hand-Eye

```bash
./build/calibrate_handeye assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml
```

它只估计相机到云台外参，不输出标定板世界位姿。

上述两个旧程序的参数相同，均逐图显示检测结果，按任意键继续：

| 参数                       | 用途                                     |
| -------------------------- | ---------------------------------------- |
| 第一个位置参数             | 包含配对 `N.jpg`、`N.txt` 的输入目录 |
| `--config-path` / `-c` | 读取圆点板、IMU 换基、内参和畸变参数     |

### 9.4 应用候选外参

核对误差、子集稳定性及实际安装偏移，再用独立采集验证固定目标的世界位置是否稳定。
将确认后的输出写入机器人实际运行配置，并保持与采集时相匹配的内参和 IMU 换基：

```yaml
R_camera2gimbal: [... 9个数 ...]
t_camera2gimbal: [... 3个数，单位米 ...]
```

不要对输出自行转置、求逆或更改平移单位。

## 10. 最终配置检查

机器人实际运行配置至少应包含：

```yaml
R_gimbal2imubody: [...]
camera_matrix: [...]
distort_coeffs: [...]
R_camera2gimbal: [...]
t_camera2gimbal: [...]
```

检查：

1. `R_gimbal2imubody` 和 `R_camera2gimbal` 的行列式接近 `+1`；
2. 两个旋转矩阵均满足 `R.transpose() * R` 接近单位阵；
3. `t_camera2gimbal` 的量级和实际安装偏移一致，单位为米；
4. 固定目标在不同云台姿态下解算出的世界位置基本不动；
5. 相机分辨率、焦距和对焦状态与内参标定时一致；
6. 若使用 yaw 漂移补偿，检查留出 RMS 和子集外参差异，并完成独立采集验证；
7. 配置中的 `yaw_offset`、`pitch_offset` 是射击补偿，不应拿来修正错误的几何标定。

## 11. `split_video` 的用途

`split_video` 不参加上述正常标定流程，只用于同步裁剪已有的录像和姿态文本：

```bash
./build/split_video records/input \
  --start-index=100 \
  --end-index=500 \
  --output-path=records/output
```

它读取 `records/input.avi` 和 `records/input.txt`，输出同样配对的 `.avi` 与 `.txt`。
它不会把视频转换成手眼程序需要的连续编号 `N.jpg`、`N.txt`。
