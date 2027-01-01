#ifndef IO__HEAVY__HEAVY_IMU_HPP
#define IO__HEAVY__HEAVY_IMU_HPP

#ifdef SP_VISION_WITH_HEAVY

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <Eigen/Geometry>

#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <rclcpp/rclcpp.hpp>

#include "tools/thread_safe_queue.hpp"

namespace io
{
// 订阅 rm27_heavy 的云台 IMU：/dynamic_joint_states 中 gimbal_imu 的状态接口
class HeavyIMU
{
public:
  HeavyIMU(
    const std::string & topic = "/dynamic_joint_states",
    const std::string & sensor = "gimbal_imu");
  ~HeavyIMU();

  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);

private:
  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  void callback(const control_msgs::msg::DynamicJointState::SharedPtr msg);

  std::string sensor_;
  bool owns_context_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr subscription_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;

  tools::ThreadSafeQueue<IMUData> queue_;
  IMUData data_ahead_, data_behind_;
};

}  // namespace io

#endif  // SP_VISION_WITH_HEAVY

#endif  // IO__HEAVY__HEAVY_IMU_HPP
