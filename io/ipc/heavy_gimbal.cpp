#include "heavy_gimbal.hpp"

#include "tools/yaml.hpp"

namespace io
{
namespace
{
std::string read_shm_name(const std::string & config_path)
{
  const auto yaml = tools::load(config_path);
  if (!yaml["heavy_shm"]) return ipc::kDefaultShmName;

  const auto name = yaml["heavy_shm"].as<std::string>();
  return name.empty() ? std::string(ipc::kDefaultShmName) : name;
}

GimbalMode to_gimbal_mode(ipc::GimbalMode mode)
{
  switch (mode) {
    case ipc::GimbalMode::kAutoAim:
      return GimbalMode::AUTO_AIM;
    case ipc::GimbalMode::kSmallBuff:
      return GimbalMode::SMALL_BUFF;
    case ipc::GimbalMode::kBigBuff:
      return GimbalMode::BIG_BUFF;
    case ipc::GimbalMode::kIdle:
    default:
      return GimbalMode::IDLE;
  }
}
}  // namespace

HeavyGimbal::HeavyGimbal() : ipc_(ipc::kDefaultShmName) {}

HeavyGimbal::HeavyGimbal(const std::string & config_path) : ipc_(read_shm_name(config_path)) {}

HeavyGimbal::~HeavyGimbal() = default;

GimbalMode HeavyGimbal::mode() const { return to_gimbal_mode(feedback().mode); }

GimbalState HeavyGimbal::state() const
{
  const auto fb = feedback();

  GimbalState state{};
  state.yaw = fb.yaw;
  state.yaw_vel = fb.yaw_vel;
  state.pitch = fb.pitch;
  state.pitch_vel = fb.pitch_vel;
  state.bullet_speed = fb.bullet_speed;
  state.bullet_count = fb.bullet_count;
  return state;
}

std::string HeavyGimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond HeavyGimbal::q(std::chrono::steady_clock::time_point t)
{
  return ipc_.imu_at(t);
}

void HeavyGimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  if (!control) {
    ipc_.release();
    return;
  }

  ipc_.send(true, fire, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc);
}

void HeavyGimbal::send(io::VisionToGimbal vision_to_gimbal)
{
  const uint8_t mode = vision_to_gimbal.mode;
  const bool control = mode == 1 || mode == 2;
  const bool fire = mode == 2;

  send(
    control, fire, vision_to_gimbal.yaw, vision_to_gimbal.yaw_vel, vision_to_gimbal.yaw_acc,
    vision_to_gimbal.pitch, vision_to_gimbal.pitch_vel, vision_to_gimbal.pitch_acc);
}

ipc::HeavyFeedback HeavyGimbal::feedback() const
{
  ipc::HeavyFeedback feedback{};
  ipc_.read(feedback);
  return feedback;
}

}  // namespace io
