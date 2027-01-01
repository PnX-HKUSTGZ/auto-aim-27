#ifndef IO__IPC__HEAVY_IPC_HPP
#define IO__IPC__HEAVY_IPC_HPP

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include <Eigen/Geometry>

#include "ipc_layout.hpp"
#include "shared_memory.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
// rm27_heavy 共享内存接口（视觉侧）。
// 写：VisionCommand -> rm27_heavy；读：HeavyFeedback <- rm27_heavy。
// imu_at() 与 DM_IMU/CBoard/HeavyIMU 一样按时间戳插值，需要至少两帧反馈。
class HeavyIPC
{
public:
  static constexpr std::chrono::milliseconds kDefaultMaxAge{100};

  explicit HeavyIPC(const std::string & shm_name = ipc::kDefaultShmName);
  ~HeavyIPC();

  HeavyIPC(const HeavyIPC &) = delete;
  HeavyIPC & operator=(const HeavyIPC &) = delete;

  // 读取最新一帧反馈快照（非阻塞）；尚无反馈或读取失败时返回 false
  bool read(ipc::HeavyFeedback & feedback) const;

  // 读取最新反馈，并检查时间戳不超过 max_age
  bool read_fresh(
    ipc::HeavyFeedback & feedback,
    std::chrono::nanoseconds max_age = kDefaultMaxAge) const;

  // 按时间戳插值得到云台姿态（wxyz）
  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);

  // 发送云台控制命令。control=false 表示释放控制
  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch,
    float pitch_vel, float pitch_acc);

  // 发送命令；stamp_ns 与 sequence 由本类自动填充
  void send(const ipc::VisionCommand & command);

  // 释放云台控制（mode=kRelease）
  void release();

private:
  struct Sample
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  void poll_thread();

  ipc::SharedMemory shm_;
  std::thread poll_thread_;
  std::atomic<bool> quit_{false};

  tools::ThreadSafeQueue<Sample> queue_;
  Sample data_ahead_, data_behind_;

  std::mutex send_mutex_;
  uint32_t sequence_{0};
};

}  // namespace io

#endif  // IO__IPC__HEAVY_IPC_HPP
