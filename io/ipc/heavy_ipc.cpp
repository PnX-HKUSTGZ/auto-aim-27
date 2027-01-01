#include "heavy_ipc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "tools/logger.hpp"

namespace io
{
HeavyIPC::HeavyIPC(const std::string & shm_name) : shm_(shm_name), queue_(5000)
{
  poll_thread_ = std::thread(&HeavyIPC::poll_thread, this);

  tools::logger()->info("[HeavyIPC] Waiting for rm27_heavy feedback on {}...", shm_name);
  queue_.pop(data_ahead_);
  queue_.pop(data_behind_);
  tools::logger()->info("[HeavyIPC] Opened.");
}

HeavyIPC::~HeavyIPC()
{
  release();
  quit_.store(true, std::memory_order_relaxed);
  if (poll_thread_.joinable()) poll_thread_.join();
}

bool HeavyIPC::read(ipc::HeavyFeedback & feedback) const
{
  return shm_.get()->heavy_feedback.read(feedback);
}

bool HeavyIPC::read_fresh(
  ipc::HeavyFeedback & feedback, std::chrono::nanoseconds max_age) const
{
  if (!read(feedback)) return false;
  if (feedback.stamp_ns == 0) return false;

  const uint64_t now = ipc::monotonic_now_ns();
  if (now < feedback.stamp_ns) return false;

  return now - feedback.stamp_ns <= static_cast<uint64_t>(max_age.count());
}

Eigen::Quaterniond HeavyIPC::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  if (data_behind_.timestamp < timestamp) data_ahead_ = data_behind_;

  while (true) {
    queue_.pop(data_behind_);
    if (data_behind_.timestamp > timestamp) break;
    data_ahead_ = data_behind_;
  }

  Eigen::Quaterniond q_a = data_ahead_.q.normalized();
  Eigen::Quaterniond q_b = data_behind_.q.normalized();
  auto t_a = data_ahead_.timestamp;
  auto t_b = data_behind_.timestamp;
  auto t_c = timestamp;
  std::chrono::duration<double> t_ab = t_b - t_a;
  std::chrono::duration<double> t_ac = t_c - t_a;

  if (t_ab.count() <= 0.0) return q_b;

  // 四元数插值
  auto k = std::clamp(t_ac / t_ab, 0.0, 1.0);
  return q_a.slerp(k, q_b).normalized();
}

void HeavyIPC::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  ipc::VisionCommand command;
  command.mode = !control ? ipc::CommandMode::kRelease
                          : (fire ? ipc::CommandMode::kControlFire : ipc::CommandMode::kControl);
  command.yaw = yaw;
  command.yaw_vel = yaw_vel;
  command.yaw_acc = yaw_acc;
  command.pitch = pitch;
  command.pitch_vel = pitch_vel;
  command.pitch_acc = pitch_acc;
  send(command);
}

void HeavyIPC::send(const ipc::VisionCommand & command)
{
  ipc::VisionCommand out = command;
  out.stamp_ns = ipc::monotonic_now_ns();

  std::lock_guard<std::mutex> lock(send_mutex_);
  out.sequence = ++sequence_;
  shm_.get()->vision_command.publish(out);
}

void HeavyIPC::release() { send(false, false, 0.F, 0.F, 0.F, 0.F, 0.F, 0.F); }

void HeavyIPC::poll_thread()
{
  uint64_t last_stamp = 0;
  while (!quit_.load(std::memory_order_relaxed)) {
    ipc::HeavyFeedback feedback;
    if (shm_.get()->heavy_feedback.read(feedback) && feedback.stamp_ns != 0 &&
        feedback.stamp_ns != last_stamp) {
      last_stamp = feedback.stamp_ns;
      Eigen::Quaterniond q(
        feedback.quaternion[0], feedback.quaternion[1], feedback.quaternion[2],
        feedback.quaternion[3]);
      if (q.coeffs().allFinite() && q.squaredNorm() > 1e-6) {
        queue_.push({q.normalized(), ipc::to_steady_time(feedback.stamp_ns)});
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

}  // namespace io
