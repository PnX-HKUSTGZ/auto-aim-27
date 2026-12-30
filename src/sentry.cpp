#include <fmt/core.h>

#include <chrono>
#include <cstdio>
#include <cstdint>
#include <exception>
#include <limits>
#include <list>
#include <memory>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <unistd.h>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/ros2/ros2.hpp"
#include "tasks/auto_aim/auto_aim_scene.hpp"
#include "tasks/auto_aim/multithread/sentry_command_loop.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/exiter.hpp"
#include "tools/foxglove_server.hpp"
#include "foxglove_scene_schema.hpp"
#include "tools/instance_lock.hpp"
#include "tools/logger.hpp"
#include "tools/plotter.hpp"

using namespace std::chrono;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | /home/pnx/pnx_autoaim_sp/auto-aim-new/configs/sentry.yaml | 位置参数，yaml配置文件路径 }"
  "{foxglove       | false                   | 启用 Foxglove 三维可视化 }"
  "{foxglove-host  | 127.0.0.1               | Foxglove WebSocket 监听 IP，远程连接用 0.0.0.0 }"
  "{foxglove-port  | 8765                    | Foxglove WebSocket 监听端口 }"
  "{command-debug | false                   | 输出实时命令诊断到 Plotter（127.0.0.1:9870） }";

int run_sentry(int argc, char * argv[])
{
  tools::Exiter exiter;

  // 单实例：第二个进程在碰硬件之前直接退出，避免抢串口/相机。
  const std::string lock_path = "/tmp/sentry_autoaim_" + std::to_string(::getuid()) + ".lock";
  tools::InstanceLock instance_lock(lock_path);
  if (!instance_lock.acquired()) {
    std::fprintf(stderr, "[sentry] %s\n", instance_lock.error().c_str());
    return 1;
  }

  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  const bool foxglove_enabled = cli.get<bool>("foxglove");
  const std::string foxglove_host = cli.get<std::string>("foxglove-host");
  const int foxglove_port = cli.get<int>("foxglove-port");
  const bool command_debug = cli.get<bool>("command-debug");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  if (foxglove_enabled && (foxglove_port < 1 || foxglove_port > 65535)) {
    std::fprintf(stderr, "[sentry] Foxglove port must be in [1, 65535]\n");
    return 1;
  }
  std::unique_ptr<tools::Plotter> plotter;
  if (command_debug) plotter = std::make_unique<tools::Plotter>();

  std::unique_ptr<tools::FoxgloveServer> foxglove;
  std::unique_ptr<auto_aim::AutoAimVisualizer> foxglove_visualizer;
  if (foxglove_enabled) {
    try {
      foxglove_visualizer = std::make_unique<auto_aim::AutoAimVisualizer>(config_path);
      foxglove = std::make_unique<tools::FoxgloveServer>(
        foxglove_host, static_cast<std::uint16_t>(foxglove_port),
        std::vector<tools::FoxgloveServer::Channel>{
          {1, "/auto_aim/targets", "foxglove.SceneUpdate", tools::kFoxgloveSceneSchema},
          {2, "/auto_aim/transforms", "foxglove.FrameTransform",
           tools::kFoxgloveTransformSchema},
          {3, "/auto_aim/camera_transform", "foxglove.FrameTransform",
           tools::kFoxgloveTransformSchema}},
        "sentry");
      tools::logger()->info(
        "Foxglove: ws://{}:{}, frame tree world -> gimbal -> camera",
        foxglove_host, foxglove_port);
    } catch (const std::exception & error) {
      tools::logger()->error("Cannot start Foxglove: {}", error.what());
      return 1;
    }
  }

  io::Gimbal gimbal(config_path);
  if (exiter.exit()) return 0;

  io::ROS2 ros2(gimbal);
  if (exiter.exit()) return 0;

  io::Camera camera(config_path);
  if (exiter.exit()) return 0;
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);

  omniperception::Decider decider(config_path);

  using CommandLoop = auto_aim::multithread::SentryCommandLoop;
  // The worker owns planning and all vision-command submissions. It reads only
  // mode/bullet speed; measured gimbal angles are not used as a firing gate.
  CommandLoop commands(
    config_path,
    [&] {
      return CommandLoop::Context{
        gimbal.mode() == io::GimbalMode::AUTO_AIM, gimbal.state().bullet_speed};
    },
    [&](const auto_aim::Plan & plan) {
      gimbal.send(
        plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc,
        plan.pitch, plan.pitch_vel, plan.pitch_acc);
    });

  cv::Mat img;

  std::chrono::steady_clock::time_point timestamp;
  std::chrono::steady_clock::time_point last_observation{};
  auto last_mode = io::GimbalMode::IDLE;
  std::uint64_t last_debug_sequence = 0;
  int frame_count = 0;
  auto last_fps_time = steady_clock::now();

  while (!exiter.exit()) {
    camera.read(img, timestamp);
    if (exiter.exit()) break;
    if (commands.snapshot().status == "stopped") return 1;
    if (img.empty()) {
      commands.push({}, steady_clock::now(), {});
      last_observation = {};
      ros2.publish(Eigen::Vector4d::Zero());
      continue;
    }
    frame_count++;
    auto now = steady_clock::now();
    auto elapsed = duration_cast<milliseconds>(now - last_fps_time).count();
    if (elapsed >= 1000) {
      tools::logger()->info("[sentry] {:.2f} fps", frame_count * 1000.0 / elapsed);
      frame_count = 0;
      last_fps_time = now;
    }

    // Keep the repository's existing image/attitude transform and coordinate convention.
    Eigen::Quaterniond q = gimbal.q(timestamp);
    if (exiter.exit()) break;

    /// 自瞄核心逻辑
    solver.set_R_gimbal2world(q);

    const auto mode = gimbal.mode();
    if (mode != last_mode) {
      commands.push({}, timestamp, {});
      tracker = std::make_unique<auto_aim::Tracker>(config_path, solver);
      last_observation = {};
      last_mode = mode;
      tools::logger()->info("[sentry] Switch to {}", gimbal.str(mode));
    }
    std::list<auto_aim::Armor> armors;
    std::list<auto_aim::Target> targets;
    if (mode == io::GimbalMode::AUTO_AIM) {
      armors = yolo.detect(img);
      decider.get_invincible_armor(ros2.subscribe_enemy_status());
      decider.armor_filter(armors);
      decider.get_auto_aim_target(armors, ros2.subscribe_autoaim_target());
      decider.set_priority(armors);
      targets = tracker->track(armors, timestamp);
      if (targets.empty()) last_observation = {};
      else if (tracker->state() == "tracking" || tracker->state() == "detecting")
        last_observation = timestamp;
    }
    commands.push(targets, timestamp, last_observation);

    // Read one synchronized output snapshot; do not read Planner members across threads.
    const auto output = commands.snapshot();
    const auto & command = output.plan;
    if (plotter && output.sequence != last_debug_sequence) {
      last_debug_sequence = output.sequence;
      plotter->plot({
        {"t", duration<double>(output.timestamp.time_since_epoch()).count()},
        {"backend", commands.backend()}, {"status", output.status},
        {"sequence", output.sequence}, {"control", command.control},
        {"fire_requested", output.fire_requested}, {"fire", command.fire},
        {"target_yaw", command.target_yaw}, {"target_pitch", command.target_pitch},
        {"plan_yaw", command.yaw}, {"plan_yaw_vel", command.yaw_vel},
        {"plan_yaw_acc", command.yaw_acc}, {"plan_pitch", command.pitch},
        {"plan_pitch_vel", command.pitch_vel}, {"plan_pitch_acc", command.pitch_acc},
        {"lock_id", output.lock_id}, {"aim_point_id", output.aim_point_id},
        {"input_age_ms", output.input_age_ms},
        {"observation_age_ms", output.observation_age_ms}, {"solve_ms", output.solve_ms}});
    }

    /// ROS2通信
    Eigen::Vector4d target_info = decider.get_target_info(armors, targets);

    ros2.publish(target_info);

    if (foxglove) {
      const auto timestamp_ns = static_cast<std::uint64_t>(
        duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count());
      const Eigen::Quaterniond attitude(solver.R_gimbal2world());
      const double bullet_speed = command.control
                                    ? output.bullet_speed
                                    : std::numeric_limits<double>::quiet_NaN();
      const double command_yaw = command.control
                                   ? command.yaw
                                   : std::numeric_limits<double>::quiet_NaN();
      const double command_pitch = command.control
                                     ? command.pitch
                                     : std::numeric_limits<double>::quiet_NaN();
      const auto scene = foxglove_visualizer->make_scene(
        targets, bullet_speed, command_yaw, command_pitch, attitude, timestamp_ns, armors);
      foxglove->publish(
        timestamp_ns,
        {{2, foxglove_visualizer->make_gimbal_transform(attitude, timestamp_ns).dump()},
         {3, foxglove_visualizer->make_camera_transform(timestamp_ns).dump()},
         {1, scene.dump()}});
    }
  }
  return 0;
}

int main(int argc, char * argv[])
{
  try {
    return run_sentry(argc, argv);
  } catch (const std::exception & error) {
    // Unwind the command loop (join + stop submission) before the serial object.
    tools::logger()->error("[sentry] {}", error.what());
    return 1;
  }
}
