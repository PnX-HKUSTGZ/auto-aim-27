#include <fmt/core.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <opencv2/opencv.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include "io/camera.hpp"
#include "io/command.hpp"
#include "io/gimbal/gimbal.hpp"
#include "io/ros2/ros2.hpp"
#include "tasks/auto_aim/auto_aim_scene.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tools/exiter.hpp"
#include "tools/foxglove_server.hpp"
#include "foxglove_scene_schema.hpp"
#include "tools/instance_lock.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | /home/pnx/pnx_autoaim_sp/auto-aim-new/configs/sentry.yaml | 位置参数，yaml配置文件路径 }"
  "{foxglove       | false                   | 启用 Foxglove 三维可视化 }"
  "{foxglove-host  | 127.0.0.1               | Foxglove WebSocket 监听 IP，远程连接用 0.0.0.0 }"
  "{foxglove-port  | 8765                    | Foxglove WebSocket 监听端口 }";

int main(int argc, char * argv[])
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
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }
  if (foxglove_enabled && (foxglove_port < 1 || foxglove_port > 65535)) {
    std::fprintf(stderr, "[sentry] Foxglove port must be in [1, 65535]\n");
    return 1;
  }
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

  std::unique_ptr<tools::Plotter> plotter;
  steady_clock::duration plot_period{};
  try {
    const auto config = tools::load(config_path)["plotjuggler"];
    if (config && config["enabled"] && config["enabled"].as<bool>()) {
      const auto host = config["host"] ? config["host"].as<std::string>() : "127.0.0.1";
      const auto port = config["port"] ? config["port"].as<int>() : 9870;
      const auto hz = config["max_hz"] ? config["max_hz"].as<double>() : 50.0;
      if (port < 1 || port > 65535 || !std::isfinite(hz) || hz < 1.0 || hz > 1000.0)
        throw std::invalid_argument("plotjuggler: port must be 1..65535, max_hz must be 1..1000");
      plot_period = duration_cast<steady_clock::duration>(duration<double>(1.0 / hz));
      plotter = std::make_unique<tools::Plotter>(host, static_cast<std::uint16_t>(port));
      tools::logger()->info("[PlotJuggler] UDP {}:{}, max {} Hz", host, port, hz);
    }
  } catch (const std::exception & error) {
    tools::logger()->error("Cannot configure PlotJuggler: {}", error.what());
    return 1;
  }

  io::Gimbal gimbal(config_path);
  if (exiter.exit()) return 0;

  io::ROS2 ros2(gimbal);
  if (exiter.exit()) return 0;

  io::Camera camera(config_path);
  if (exiter.exit()) return 0;
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);
  auto_aim::Shooter shooter(config_path);

  omniperception::Decider decider(config_path);

  cv::Mat img;

  std::chrono::steady_clock::time_point timestamp;
  int frame_count = 0;
  auto last_fps_time = steady_clock::now();
  const auto plot_start = steady_clock::now();
  auto next_plot = plot_start;

  while (!exiter.exit()) {
    camera.read(img, timestamp);
    if (exiter.exit()) break;
    frame_count++;
    auto now = steady_clock::now();
    auto elapsed = duration_cast<milliseconds>(now - last_fps_time).count();
    if (elapsed >= 1000) {
      tools::logger()->info("[sentry] {:.2f} fps", frame_count * 1000.0 / elapsed);
      frame_count = 0;
      last_fps_time = now;
    }

    Eigen::Quaterniond q = gimbal.q(timestamp);
    if (exiter.exit()) break;
    auto gs = gimbal.state();

    /// 自瞄核心逻辑
    solver.set_R_gimbal2world(q);

    Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    auto armors = yolo.detect(img);
    decider.get_invincible_armor(ros2.subscribe_enemy_status());
    decider.armor_filter(armors);
    decider.get_auto_aim_target(armors, ros2.subscribe_autoaim_target());
    decider.set_priority(armors);
    auto targets = tracker.track(armors, timestamp);

    auto command = planner.plan(
      targets.empty() ? std::nullopt : std::make_optional(targets.front()), gs.bullet_speed);
    // const io::Command shooter_command{
    //   command.control, command.fire, command.yaw, command.pitch};
    // // Update Shooter every frame, including frames where Planner withholds fire.
    // command.fire = shooter.shoot(shooter_command, command.fire, targets, gimbal_pos);

    gimbal.send(
      command.control, command.fire, command.yaw, command.yaw_vel, command.yaw_acc,
      command.pitch, command.pitch_vel, command.pitch_acc);

    if (plotter) {
      const auto plot_now = steady_clock::now();
      if (plot_now >= next_plot) {
        next_plot = plot_now + plot_period;
        // 主循环命令与最新反馈的快照，不代表同一采样时刻或串口发送确认。
        const auto feedback = gimbal.state();
        const auto to_rad = M_PI / 180.0;
        // 无有效规划时参考输出 null（JSON 对 NaN 的编码），避免误认为目标角跳到 0。
        const auto invalid = std::numeric_limits<double>::quiet_NaN();
        plotter->plot({
          {"t", tools::delta_time(plot_now, plot_start)},
          {"target_present", targets.empty() ? 0 : 1},
          // 与本帧命令对应的 MPC 前参考：已选板、预测和补偿，并非相机原始测量。
          {"target_yaw", command.control ? command.target_yaw : invalid},
          {"target_pitch", command.control ? command.target_pitch : invalid},
          {"target_yaw_vel", command.control ? command.target_yaw_vel : invalid},
          {"target_w", targets.empty() ? invalid : targets.front().ekf_x()[7]},
          {"lock_id", planner.lock_id()},
          {"aim_point_id", planner.aim_point_id()},
          {"cmd_mode", command.control ? (command.fire ? 2 : 1) : 0},
          {"cmd_yaw", command.yaw},
          {"cmd_pitch", command.pitch},
          {"cmd_yaw_vel", command.yaw_vel},
          {"cmd_pitch_vel", command.pitch_vel},
          {"cmd_yaw_acc", command.yaw_acc},
          {"cmd_pitch_acc", command.pitch_acc},
          // 沿用电控反馈的度制、pitch 反向约定，角速度使用相同换算。
          {"feedback_yaw", feedback.yaw * to_rad},
          {"feedback_pitch", -feedback.pitch * to_rad},
          {"feedback_yaw_vel", feedback.yaw_vel * to_rad},
          {"feedback_pitch_vel", -feedback.pitch_vel * to_rad}});
      }
    }

    /// ROS2通信
    Eigen::Vector4d target_info = decider.get_target_info(armors, targets);

    ros2.publish(target_info);

    if (foxglove) {
      const auto timestamp_ns = static_cast<std::uint64_t>(
        duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count());
      const Eigen::Quaterniond attitude(solver.R_gimbal2world());
      const double bullet_speed = command.control
                                    ? gs.bullet_speed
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
