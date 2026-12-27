#include <fmt/core.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
#include <opencv2/core.hpp>
#include <string>
#include <thread>
#include <vector>

#include "io/gimbal/gimbal.hpp"

namespace
{
using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ?     |       | 输出命令行参数说明}"
  "{self-test          | false | 运行无硬件算法自检}"
  "{min-angle-degree   | 3.0   | 单个有效相对旋转的最小角度}"
  "{min-total-degree   | 25.0  | 每个机械轴要求的最小运动范围}"
  "{@config-path       |       | 包含com_port和baud_rate的yaml配置文件路径}";

enum class Phase
{
  Yaw,
  Pitch
};

struct MotionSample
{
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  double joint = 0;
  uint64_t sequence = 0;
};

struct AxisFit
{
  Eigen::Vector3d axis = Eigen::Vector3d::Zero();
  double motion_range_degree = 0;
  double axis_rms_degree = 0;
  double feedback_correlation = 0;
  std::size_t valid_count = 0;
};

double degree(double radian) { return radian * 180.0 / CV_PI; }

bool valid(const io::GimbalOrientationSample & sample)
{
  const auto & c = sample.q.coeffs();
  return c.allFinite() && std::isfinite(sample.yaw) && std::isfinite(sample.pitch) &&
         sample.q.norm() > 1e-6;
}

Eigen::Matrix3d relative_rotation(
  const Eigen::Matrix3d & reference, const Eigen::Matrix3d & current, Phase phase)
{
  // With R(q) = A * Rz(yaw) * Rx(pitch) * A^T:
  //   yaw:   R_i * R_0^T = A * Rz(delta_yaw) * A^T
  //   pitch: R_0^T * R_i = A * Rx(delta_pitch) * A^T
  // The other joint may therefore stay at any fixed angle.
  if (phase == Phase::Yaw) return current * reference.transpose();
  return reference.transpose() * current;
}

Eigen::Vector3d rotation_vector(const Eigen::Matrix3d & rotation)
{
  const Eigen::AngleAxisd angle_axis(rotation);
  return angle_axis.angle() * angle_axis.axis();
}

AxisFit fit_axis(
  const std::vector<MotionSample> & samples, Phase phase, double min_angle_degree,
  double min_total_degree)
{
  if (samples.size() < 10) {
    throw std::runtime_error("有效姿态样本不足10个；请检查0x5A发送频率并延长采集时间");
  }

  const Eigen::Matrix3d reference = samples.front().q.normalized().toRotationMatrix();
  const double reference_joint = samples.front().joint;
  const double min_angle = min_angle_degree * CV_PI / 180.0;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  std::vector<Eigen::Vector3d> vectors;
  std::vector<double> joint_deltas;
  double max_angle = 0;

  for (const auto & sample : samples) {
    const Eigen::Matrix3d current = sample.q.normalized().toRotationMatrix();
    const Eigen::Vector3d vector = rotation_vector(relative_rotation(reference, current, phase));
    const double angle = vector.norm();
    max_angle = std::max(max_angle, angle);
    if (angle < min_angle) continue;

    covariance.noalias() += vector * vector.transpose();
    vectors.push_back(vector);
    joint_deltas.push_back(sample.joint - reference_joint);
  }

  if (degree(max_angle) < min_total_degree) {
    throw std::runtime_error(fmt::format(
      "机械轴运动范围只有{:.1f}度，小于要求的{:.1f}度", degree(max_angle), min_total_degree));
  }
  if (vectors.size() < 5) {
    throw std::runtime_error("超过最小转角的有效样本不足5个；请缓慢转动更大的角度");
  }

  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(covariance);
  if (eigensolver.info() != Eigen::Success) throw std::runtime_error("旋转轴特征分解失败");
  Eigen::Vector3d axis = eigensolver.eigenvectors().col(2).normalized();

  // The eigenvector is an unoriented line. Use the yaw/pitch feedback from the
  // same 0x5A packets to choose the direction that corresponds to increasing
  // mechanical joint feedback.
  double direction_score = 0;
  double projected_square_sum = 0;
  double joint_square_sum = 0;
  for (std::size_t i = 0; i < vectors.size(); ++i) {
    const double projected = axis.dot(vectors[i]);
    direction_score += projected * joint_deltas[i];
    projected_square_sum += projected * projected;
    joint_square_sum += joint_deltas[i] * joint_deltas[i];
  }

  double correlation = 0;
  if (projected_square_sum > 1e-12 && joint_square_sum > 1e-12) {
    correlation = direction_score / std::sqrt(projected_square_sum * joint_square_sum);
    if (direction_score < 0) axis = -axis;
    correlation = std::abs(correlation);
  } else {
    // Some firmware does not provide meaningful joint feedback. In that case
    // the operator must perform the requested positive motion.
    const auto furthest = std::max_element(
      vectors.begin(), vectors.end(),
      [](const auto & a, const auto & b) { return a.squaredNorm() < b.squaredNorm(); });
    if (axis.dot(*furthest) < 0) axis = -axis;
    fmt::print(
      stderr,
      "警告：该轴反馈角没有明显变化，轴正方向按操作员执行的正向运动确定。\n");
  }

  double weighted_error_square_sum = 0;
  double weight_sum = 0;
  for (const auto & vector : vectors) {
    const double weight = vector.squaredNorm();
    const double cosine = std::clamp(std::abs(axis.dot(vector.normalized())), 0.0, 1.0);
    const double error = std::acos(cosine);
    weighted_error_square_sum += weight * error * error;
    weight_sum += weight;
  }

  return {
    axis,
    degree(max_angle),
    degree(std::sqrt(weighted_error_square_sum / weight_sum)),
    correlation,
    vectors.size()};
}

MotionSample convert(const io::GimbalOrientationSample & sample, Phase phase)
{
  // The serial protocol uses the opposite pitch sign from the vision/gimbal
  // coordinate convention. Gimbal::send() performs the same conversion for
  // commands. Positive gimbal pitch is rotation around +X: looking up.
  const double joint = phase == Phase::Yaw ? sample.yaw : -sample.pitch;
  return {sample.q.normalized(), joint, sample.sequence};
}

io::GimbalOrientationSample latest_valid(io::Gimbal & gimbal)
{
  io::GimbalOrientationSample sample;
  for (int i = 0; i < 100 && !gimbal.latest_orientation(sample); ++i) {
    std::this_thread::sleep_for(10ms);
  }
  if (!gimbal.latest_orientation(sample) || !valid(sample)) {
    throw std::runtime_error("没有收到有效的最新四元数");
  }
  return sample;
}

void wait_enter(const std::string & message)
{
  fmt::print("{}\n", message);
  std::string line;
  if (!std::getline(std::cin, line)) throw std::runtime_error("标准输入已关闭");
}

std::vector<MotionSample> capture_phase(
  io::Gimbal & gimbal, Phase phase, double min_total_degree)
{
  const char * name = phase == Phase::Yaw ? "yaw" : "pitch";
  const char * other = phase == Phase::Yaw ? "pitch" : "yaw";
  const char * motion = phase == Phase::Yaw ? "水平向左或向右" : "向上或向下（抬头/低头）";
  const char * positive = phase == Phase::Yaw ? "向左" : "向上（抬头）";
  wait_enter(fmt::format(
    "准备采集{}轴：保持{}轴不动。建议先记住当前姿态，按Enter开始。", name, other));

  std::vector<MotionSample> samples;
  std::atomic<bool> stop = false;
  uint64_t last_sequence = 0;

  const auto first = latest_valid(gimbal);
  samples.push_back(convert(first, phase));
  last_sequence = first.sequence;

  std::thread sampler([&] {
    auto last_display = std::chrono::steady_clock::now();
    while (!stop.load()) {
      io::GimbalOrientationSample sample;
      if (gimbal.latest_orientation(sample) && sample.sequence != last_sequence && valid(sample)) {
        last_sequence = sample.sequence;
        samples.push_back(convert(sample, phase));
      }

      const auto now = std::chrono::steady_clock::now();
      if (now - last_display >= 200ms && gimbal.latest_orientation(sample)) {
        fmt::print(
          stderr, "\r实时反馈 yaw(gimbal)={:+.4f}, pitch(gimbal)={:+.4f}, 已采集{}帧    ",
          sample.yaw, -sample.pitch, samples.size());
        std::fflush(stderr);
        last_display = now;
      }
      std::this_thread::sleep_for(2ms);
    }
  });

  fmt::print(
    "现在只让云台{}，累计至少{:.1f}度；保持另一轴不动，不要来回晃。"
    "建议平稳{}，完成后按Enter。\n",
    motion, min_total_degree, positive);
  std::string line;
  const bool input_ok = static_cast<bool>(std::getline(std::cin, line));
  stop = true;
  sampler.join();
  fmt::print(stderr, "\n");
  if (!input_ok) throw std::runtime_error("标准输入已关闭");

  const auto last = latest_valid(gimbal);
  if (last.sequence != last_sequence) samples.push_back(convert(last, phase));
  return samples;
}

Eigen::Matrix3d make_rotation(const Eigen::Vector3d & x_raw, const Eigen::Vector3d & z_raw)
{
  if (std::abs(x_raw.dot(z_raw)) > std::cos(30.0 * CV_PI / 180.0)) {
    throw std::runtime_error("测得的yaw轴和pitch轴夹角过小；采集时很可能混动了两个轴");
  }

  const Eigen::Vector3d y_raw = z_raw.cross(x_raw).normalized();
  Eigen::Matrix3d approximate;
  approximate.col(0) = x_raw;
  approximate.col(1) = y_raw;
  approximate.col(2) = z_raw;

  const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
    approximate, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d u = svd.matrixU();
  const Eigen::Matrix3d v = svd.matrixV();
  Eigen::Matrix3d rotation = u * v.transpose();
  if (rotation.determinant() < 0) {
    u.col(2) *= -1;
    rotation = u * v.transpose();
  }
  return rotation;
}

Eigen::Matrix3d nearest_ideal_rotation(const Eigen::Matrix3d & rotation)
{
  // Search the 24 proper signed permutation matrices. Maximizing trace(C^T R)
  // is equivalent to minimizing the rotation angle between candidate C and R.
  Eigen::Matrix3d best = Eigen::Matrix3d::Identity();
  double best_score = -std::numeric_limits<double>::infinity();
  std::array<int, 3> permutation{0, 1, 2};
  do {
    for (int sign_mask = 0; sign_mask < 8; ++sign_mask) {
      Eigen::Matrix3d candidate = Eigen::Matrix3d::Zero();
      for (int col = 0; col < 3; ++col) {
        candidate(permutation[col], col) = (sign_mask & (1 << col)) ? -1.0 : 1.0;
      }
      if (candidate.determinant() < 0) continue;

      const double score = (candidate.transpose() * rotation).trace();
      if (score > best_score) {
        best = candidate;
        best_score = score;
      }
    }
  } while (std::next_permutation(permutation.begin(), permutation.end()));
  return best;
}

void print_yaml_matrix(
  const char * key, const Eigen::Matrix3d & rotation, bool integer_elements = false)
{
  fmt::print("{}: [", key);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      if (row != 0 || col != 0) fmt::print(", ");
      if (integer_elements)
        fmt::print("{:.0f}", rotation(row, col));
      else
        fmt::print("{:.12g}", rotation(row, col));
    }
  }
  fmt::print("]\n");
}

void print_result(const AxisFit & pitch, const AxisFit & yaw, const Eigen::Matrix3d & rotation)
{
  const double raw_axis_angle = degree(std::acos(std::clamp(pitch.axis.dot(yaw.axis), -1.0, 1.0)));
  fmt::print(
    "\n拟合结果：\n"
    "  pitch/X轴: [{:+.8f}, {:+.8f}, {:+.8f}], 范围={:.1f}°, 轴残差RMS={:.3f}°, "
    "反馈相关性={:.4f}\n"
    "  yaw/Z轴:   [{:+.8f}, {:+.8f}, {:+.8f}], 范围={:.1f}°, 轴残差RMS={:.3f}°, "
    "反馈相关性={:.4f}\n"
    "  两轴原始夹角: {:.3f}°\n",
    pitch.axis.x(), pitch.axis.y(), pitch.axis.z(), pitch.motion_range_degree,
    pitch.axis_rms_degree, pitch.feedback_correlation, yaw.axis.x(), yaw.axis.y(), yaw.axis.z(),
    yaw.motion_range_degree, yaw.axis_rms_degree, yaw.feedback_correlation, raw_axis_angle);

  fmt::print("\n# 实测矩阵，row-major; v_imubody = R_gimbal2imubody * v_gimbal\n");
  print_yaml_matrix("R_gimbal2imubody", rotation);
  fmt::print(
    "检查: det={:.12f}, ||R^T R-I||={:.3e}\n", rotation.determinant(),
    (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm());

  const Eigen::Matrix3d ideal = nearest_ideal_rotation(rotation);
  const double ideal_difference =
    degree(Eigen::AngleAxisd(ideal.transpose() * rotation).angle());
  fmt::print("\n# 最近的理想轴对齐矩阵，仅含0/1/-1；配置时仍应使用键R_gimbal2imubody\n");
  print_yaml_matrix("R_gimbal2imubody_ideal", ideal, true);
  fmt::print("理想矩阵与实测矩阵的旋转差: {:.3f}°\n", ideal_difference);

  if (pitch.axis_rms_degree > 2.0 || yaw.axis_rms_degree > 2.0) {
    fmt::print(stderr, "警告：旋转轴残差超过2度，建议保持另一轴不动并重新采集。\n");
  }
  if (
    (pitch.feedback_correlation > 0 && pitch.feedback_correlation < 0.95) ||
    (yaw.feedback_correlation > 0 && yaw.feedback_correlation < 0.95)) {
    fmt::print(stderr, "警告：四元数旋转与机械角反馈相关性偏低，请检查时间延迟或四元数定义。\n");
  }
}

MotionSample synthetic_sample(
  const Eigen::Matrix3d & a, double yaw, double pitch, Phase phase, uint64_t sequence)
{
  const Eigen::Matrix3d gimbal_rotation =
    Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitX()).toRotationMatrix();
  io::GimbalOrientationSample raw;
  raw.q = Eigen::Quaterniond(a * gimbal_rotation * a.transpose());
  raw.yaw = yaw;
  raw.pitch = -pitch;  // 0x5A protocol convention
  raw.sequence = sequence;
  return convert(raw, phase);
}

int self_test(double min_angle_degree, double min_total_degree)
{
  const Eigen::Matrix3d expected =
    Eigen::AngleAxisd(0.71, Eigen::Vector3d(0.3, -0.5, 0.8).normalized()).toRotationMatrix();
  std::vector<MotionSample> yaw_samples;
  std::vector<MotionSample> pitch_samples;
  for (int i = 0; i <= 80; ++i) {
    const double t = static_cast<double>(i) / 80.0;
    yaw_samples.push_back(synthetic_sample(expected, -0.2 + t, 0.31, Phase::Yaw, i + 1));
    pitch_samples.push_back(
      synthetic_sample(expected, -0.47, 0.12 + 0.8 * t, Phase::Pitch, i + 1));
  }

  const auto yaw = fit_axis(yaw_samples, Phase::Yaw, min_angle_degree, min_total_degree);
  const auto pitch = fit_axis(pitch_samples, Phase::Pitch, min_angle_degree, min_total_degree);
  const Eigen::Matrix3d actual = make_rotation(pitch.axis, yaw.axis);
  print_result(pitch, yaw, actual);
  const double error = (actual - expected).norm();
  fmt::print("自检矩阵误差: {:.3e}\n", error);
  return error < 1e-10 ? 0 : 1;
}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const double min_angle_degree = cli.get<double>("min-angle-degree");
  const double min_total_degree = cli.get<double>("min-total-degree");
  if (cli.get<bool>("self-test")) return self_test(min_angle_degree, min_total_degree);

  const auto config_path = cli.get<std::string>(0);
  if (config_path.empty()) {
    fmt::print(stderr, "请传入包含com_port和可选baud_rate的yaml配置文件。\n");
    cli.printMessage();
    return 1;
  }

  try {
    fmt::print(
      "本程序不打开相机，也不读取已有R_gimbal2imubody。\n"
      "请先退出所有占用同一串口的自瞄程序，并确保可以安全地手动转动云台。\n"
      "约定：gimbal X为pitch正轴，Z为yaw正轴，Y=Z×X。\n\n");
    io::Gimbal gimbal(config_path);

    const auto yaw_samples = capture_phase(gimbal, Phase::Yaw, min_total_degree);
    const auto pitch_samples = capture_phase(gimbal, Phase::Pitch, min_total_degree);
    const auto yaw = fit_axis(yaw_samples, Phase::Yaw, min_angle_degree, min_total_degree);
    const auto pitch = fit_axis(pitch_samples, Phase::Pitch, min_angle_degree, min_total_degree);
    const Eigen::Matrix3d rotation = make_rotation(pitch.axis, yaw.axis);
    print_result(pitch, yaw, rotation);
    return 0;
  } catch (const std::exception & e) {
    fmt::print(stderr, "标定失败：{}\n", e.what());
    return 1;
  }
}
