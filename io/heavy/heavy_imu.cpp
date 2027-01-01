#include "heavy_imu.hpp"

#ifdef SP_VISION_WITH_HEAVY

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <limits>

#include "tools/logger.hpp"

namespace io
{
namespace
{
double read_interface(const control_msgs::msg::InterfaceValue & values, const std::string & name)
{
  const auto it = std::find(values.interface_names.begin(), values.interface_names.end(), name);
  if (it == values.interface_names.end()) return std::numeric_limits<double>::quiet_NaN();

  const size_t index = std::distance(values.interface_names.begin(), it);
  return index < values.values.size() ? values.values[index]
                                      : std::numeric_limits<double>::quiet_NaN();
}
}  // namespace

HeavyIMU::HeavyIMU(const std::string & topic, const std::string & sensor)
: sensor_(sensor), owns_context_(!rclcpp::ok()), queue_(5000)
{
  if (owns_context_) {
    // SIGINT 交给 tools::Exiter 处理；若由 rclcpp 直接关闭上下文，回调会停止，
    // 主线程可能永久阻塞在 imu_at() 的队列上
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }

  node_ = std::make_shared<rclcpp::Node>("heavy_imu_subscriber");
  subscription_ = node_->create_subscription<control_msgs::msg::DynamicJointState>(
    topic, rclcpp::SensorDataQoS().keep_last(1),
    std::bind(&HeavyIMU::callback, this, std::placeholders::_1));

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_thread_ = std::thread([this]() { executor_->spin(); });

  tools::logger()->info("[HeavyIMU] Waiting for {} from {}...", sensor_, topic);
  queue_.pop(data_ahead_);
  queue_.pop(data_behind_);
  tools::logger()->info("[HeavyIMU] Opened.");
}

HeavyIMU::~HeavyIMU()
{
  executor_->cancel();
  if (spin_thread_.joinable()) spin_thread_.join();
  if (owns_context_) rclcpp::shutdown();
}

Eigen::Quaterniond HeavyIMU::imu_at(std::chrono::steady_clock::time_point timestamp)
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
  std::chrono::duration<double> t_ab = t_b - t_a;
  std::chrono::duration<double> t_ac = timestamp - t_a;

  // 四元数插值
  auto k = t_ac / t_ab;
  Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();

  return q_c;
}

void HeavyIMU::callback(const control_msgs::msg::DynamicJointState::SharedPtr msg)
{
  const auto joint_it = std::find(msg->joint_names.begin(), msg->joint_names.end(), sensor_);
  if (joint_it == msg->joint_names.end()) return;

  const size_t index = std::distance(msg->joint_names.begin(), joint_it);
  if (index >= msg->interface_values.size()) return;

  const auto & interface = msg->interface_values[index];
  Eigen::Quaterniond q(
    read_interface(interface, "orientation.w"), read_interface(interface, "orientation.x"),
    read_interface(interface, "orientation.y"), read_interface(interface, "orientation.z"));
  const double quat_valid = read_interface(interface, "quat_valid");
  const double sensor_fault = read_interface(interface, "sensor_fault");

  if (!(quat_valid > 0.5) || !(sensor_fault < 0.5) || !q.coeffs().allFinite() ||
      q.squaredNorm() < 1e-6) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "[HeavyIMU] Ignoring invalid imu sample: quat_valid=%.0f sensor_fault=%.0f", quat_valid,
      sensor_fault);
    return;
  }

  queue_.push({q.normalized(), std::chrono::steady_clock::now()});
}

}  // namespace io

#endif  // SP_VISION_WITH_HEAVY
