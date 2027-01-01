#ifndef IO__IPC__HEAVY_GIMBAL_HPP
#define IO__IPC__HEAVY_GIMBAL_HPP

#include <chrono>
#include <string>

#include <Eigen/Geometry>

#include "heavy_ipc.hpp"
#include "io/gimbal/gimbal.hpp"
#include "ipc_layout.hpp"

namespace io
{
// rm27_heavy 的最终 IO，参照 io::Gimbal 封装：读取云台反馈、发送云台控制命令。
// 注意：与旧串口 io::Gimbal 不同，state() 中的 yaw/pitch/yaw_vel/pitch_vel 单位为弧度
// （rad、rad/s），不再是从串口协议转换的度；命令 yaw/pitch 为惯性系绝对目标角（rad）。
class HeavyGimbal
{
public:
  HeavyGimbal();

  // 从 yaml 配置读取可选键 heavy_shm；未配置时使用 ipc::kDefaultShmName
  explicit HeavyGimbal(const std::string & config_path);

  ~HeavyGimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  void send(io::VisionToGimbal vision_to_gimbal);

  // 最新一帧 rm27_heavy 反馈，包含 flags、detect_color、reset_tracker 等扩展信息
  ipc::HeavyFeedback feedback() const;

private:
  HeavyIPC ipc_;
};

}  // namespace io

#endif  // IO__IPC__HEAVY_GIMBAL_HPP
