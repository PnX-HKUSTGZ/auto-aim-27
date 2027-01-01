#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstring>
#include <string>
#include <thread>

#include <Eigen/Geometry>

#include "io/ipc/heavy_gimbal.hpp"
#include "io/ipc/shared_memory.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

namespace
{
std::atomic<bool> quit{false};

void on_signal(int) { quit = true; }

int run_vision(bool send_commands)
{
  io::HeavyGimbal gimbal;

  auto last_log = std::chrono::steady_clock::now() - 1s;
  auto last_send = std::chrono::steady_clock::now() - 1s;
  while (!quit) {
    auto timestamp = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(1ms);

    Eigen::Quaterniond q = gimbal.q(timestamp);

    const auto now = std::chrono::steady_clock::now();
    if (send_commands && now - last_send >= 10ms) {
      // 仅发送释放命令，避免测试误驱动真实云台
      gimbal.send(false, false, 0.F, 0.F, 0.F, 0.F, 0.F, 0.F);
      last_send = now;
    }
    if (now - last_log >= 100ms) {
      Eigen::Vector3d eulers = tools::eulers(q, 2, 1, 0) * 57.3;
      const auto state = gimbal.state();
      tools::logger()->info(
        "z{:.2f} y{:.2f} x{:.2f} degree bullet{:.1f} m/s mode={}", eulers[0], eulers[1], eulers[2],
        state.bullet_speed, gimbal.str(gimbal.mode()));
      last_log = now;
    }
  }
  return 0;
}

int run_sim()
{
  io::ipc::SharedMemory shm;
  io::ipc::SharedBlock * block = shm.get();

  const auto start = std::chrono::steady_clock::now();
  auto last_feedback_log = start - 1s;
  auto last_command_log = start - 1s;
  uint32_t feedback_sequence = 0;
  uint32_t last_command_sequence = 0;

  while (!quit) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - start).count();
    const double yaw = 0.5 * elapsed;
    const double pitch = 0.2;

    Eigen::Quaterniond q = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                           Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY());

    io::ipc::HeavyFeedback feedback;
    feedback.stamp_ns = io::ipc::monotonic_now_ns();
    feedback.sequence = ++feedback_sequence;
    feedback.flags = io::ipc::kFlagImuValid | io::ipc::kFlagGyroValid |
                     io::ipc::kFlagGimbalControlled;
    feedback.mode = io::ipc::GimbalMode::kAutoAim;
    feedback.quaternion[0] = static_cast<float>(q.w());
    feedback.quaternion[1] = static_cast<float>(q.x());
    feedback.quaternion[2] = static_cast<float>(q.y());
    feedback.quaternion[3] = static_cast<float>(q.z());
    feedback.gyro[2] = 0.5F;
    feedback.yaw = static_cast<float>(yaw);
    feedback.pitch = static_cast<float>(pitch);
    feedback.bullet_speed = 23.0F;
    block->heavy_feedback.publish(feedback);

    io::ipc::VisionCommand command;
    if (block->vision_command.read(command) && command.sequence != last_command_sequence) {
      last_command_sequence = command.sequence;
      if (now - last_command_log >= 100ms) {
        const uint64_t age_ns =
          io::ipc::monotonic_now_ns() > command.stamp_ns
            ? io::ipc::monotonic_now_ns() - command.stamp_ns
            : 0;
        tools::logger()->info(
          "[sim] command seq={} mode={} yaw={:.3f} pitch={:.3f} age={:.2f} ms",
          command.sequence, static_cast<int>(command.mode), command.yaw, command.pitch,
          age_ns * 1e-6);
        last_command_log = now;
      }
    }

    if (now - last_feedback_log >= 1s) {
      tools::logger()->info(
        "[sim] publishing feedback seq={} yaw={:.3f} rad", feedback_sequence, yaw);
      last_feedback_log = now;
    }

    std::this_thread::sleep_for(1ms);
  }
  return 0;
}
}  // namespace

int main(int argc, char * argv[])
{
  bool sim = false;
  bool send_commands = false;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--sim") == 0) {
      sim = true;
    } else if (std::strcmp(argv[i], "--send") == 0) {
      send_commands = true;
    } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
      tools::logger()->info(
        "usage: {} [--sim] [--send]\n"
        "  default: vision side (io::HeavyGimbal), read feedback and print euler angles\n"
        "  --sim:   act as rm27_heavy, publish fake feedback and print commands\n"
        "  --send:  vision side additionally sends release commands",
        argv[0]);
      return 0;
    } else {
      tools::logger()->warn("unknown argument: {}", argv[i]);
      return 2;
    }
  }

  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  return sim ? run_sim() : run_vision(send_commands);
}
