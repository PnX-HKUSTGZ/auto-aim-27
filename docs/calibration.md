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
                              ├── calibrate_robotworld_handeye（推荐）
                              └── calibrate_handeye
                                      │
                         R_camera2gimbal + t_camera2gimbal
```

| 可执行程序                       | 作用                                                  |     是否需要相机 | 是否需要 IMU 四元数 |
| -------------------------------- | ----------------------------------------------------- | ---------------: | ------------------: |
| `calibrate_gimbal_imu`         | 标定云台机械轴到 IMU-body 的旋转                      |               否 |                  是 |
| `capture`                      | 同步保存圆点板图像与四元数                            |               是 |                  是 |
| `calibrate_camera`             | 标定相机内参和畸变                                    | 否，读取已有图片 |                  否 |
| `calibrate_robotworld_handeye` | 标定相机到云台外参，并估计标定板世界位姿              | 否，读取已有数据 |   是，读取 `.txt` |
| `calibrate_handeye`            | 只标定相机到云台外参                                  | 否，读取已有数据 |   是，读取 `.txt` |
| `split_video`                  | 同步裁剪 `.avi` 与姿态 `.txt`，不是正常标定主流程 |               否 |                  否 |

两个手眼程序是替代关系，不需要依次运行。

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
参数复制到对应机器人的实际运行配置。程序只向终端打印结果，不会自动覆盖任何 YAML。

## 4. 编译标定程序

```bash
cmake -S . -B build -DSENTRY_AIM_ONLY=ON
cmake --build build --target \
  calibrate_gimbal_imu capture calibrate_camera \
  calibrate_handeye calibrate_robotworld_handeye split_video -j4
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
| `--output-folder` / `-o` | 保存连续编号的 `N.jpg` 和 `N.txt` |

窗口中按 `s` 保存，按 `q` 退出。内参图像需要覆盖画面中心、四角、不同距离和不同倾角。
文件必须从 `1.jpg` 连续编号；不要复用残留旧文件的目录，因为读取程序遇到编号断点就会
停止，旧的尾部文件也可能混入本次结果。

`N.txt` 保存对应图像时刻的四元数，顺序为 `w x y z`。内参计算本身不会使用它。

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

固定标定板，采集过程中不能移动标定板。使用手眼数据子目录：

```bash
./build/capture configs/calibration.yaml \
  --output-folder=assets/calibration_data/handeye
```

保持圆点板清晰可见，改变云台 yaw 和 pitch 后保存多组姿态。姿态应覆盖充分的角度变化，
不能只在很小范围内运动。推荐将圆点板竖直固定，因为联合 Robot-World/Hand-Eye 程序采用
竖直板坐标模型。

## 9. 第五步：计算相机到云台外参

运行前，`configs/calibration.yaml` 必须已经包含正确的：

```yaml
R_gimbal2imubody: [...]
camera_matrix: [...]
distort_coeffs: [...]
```

### 9.1 联合 Robot-World/Hand-Eye，推荐

```bash
./build/calibrate_robotworld_handeye assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml
```

它同时估计：

- `R_camera2gimbal`；
- `t_camera2gimbal`，单位米；
- 标定板到世界原点的水平距离；
- 标定板在世界系中的姿态。

### 9.2 普通 Hand-Eye

```bash
./build/calibrate_handeye assets/calibration_data/handeye \
  --config-path=configs/calibration.yaml
```

它只估计相机到云台外参，不输出标定板世界位姿。

两个程序的参数相同：

| 参数                       | 用途                                     |
| -------------------------- | ---------------------------------------- |
| 第一个位置参数             | 包含配对 `N.jpg`、`N.txt` 的输入目录 |
| `--config-path` / `-c` | 读取圆点板、IMU 换基、内参和畸变参数     |

将最终输出写入机器人实际运行配置：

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
5. 相机分辨率与内参标定时完全一致；
6. 配置中的 `yaw_offset`、`pitch_offset` 是射击补偿，不应拿来修正错误的几何标定。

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
