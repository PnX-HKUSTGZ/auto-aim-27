#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numeric>
#include <nlohmann/json.hpp>
#include <opencv2/core/eigen.hpp>
#include <opencv2/opencv.hpp>
#include <stdexcept>

#include "calibration/handeye_vertical.hpp"
#include "tools/img_tools.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ? |                                 | 输出命令行参数说明 }"
  "{config-path c  | configs/calibration.yaml        | yaml配置文件路径 }"
  "{@input-folder  | assets/calibration_data/handeye | 输入文件夹路径 }"
  "{board-pitch    | 0                               | 已知标定板pitch，degree；默认竖直 }"
  "{board-roll     | 0                               | 已知标定板roll，degree；默认竖直 }"
  "{no-display     | false                           | 不显示逐图确认窗口，用于批处理 }"
  "{max-rms        | 3                               | 重投影RMS上限，px；超限不输出外参 }"
  "{yaw-drift      | auto                            | auto:超限时自动校正航向零漂；off:禁用 }"
  "{output o       |                                 | 可选输出YAML路径，默认仅打印 }";

namespace
{
constexpr double kRadToDeg = 180.0 / CV_PI;

std::vector<double> read_values(const YAML::Node & yaml, const char * key, std::size_t size)
{
  auto values = yaml[key].as<std::vector<double>>();
  if (values.size() != size)
    throw std::invalid_argument(fmt::format("{} must contain {} values", key, size));
  for (double value : values)
    if (!std::isfinite(value)) throw std::invalid_argument(fmt::format("Invalid {}", key));
  return values;
}

Eigen::Quaterniond read_q(const std::string & path)
{
  std::ifstream input(path);
  double w, x, y, z;
  if (!(input >> w >> x >> y >> z))
    throw std::runtime_error("Missing or invalid quaternion: " + path);
  Eigen::Quaterniond q(w, x, y, z);
  if (!q.coeffs().allFinite() || !std::isfinite(q.norm()) || q.norm() < 1e-6)
    throw std::runtime_error("Invalid quaternion: " + path);
  return q.normalized();
}

std::vector<double> read_capture_times(
  const std::string & folder, const std::vector<int> & ids,
  const std::vector<Eigen::Quaterniond> & quaternions, const std::vector<cv::Size> & sizes,
  const YAML::Node & config)
{
  std::vector<double> times;
  std::int64_t first = 0, previous = 0;
  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto path = fmt::format("{}/{}.json", folder, ids[i]);
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Yaw drift recovery needs capture timestamps: " + path);
    nlohmann::json m;
    input >> m;
    if (m.contains("offline_yaw_drift"))
      throw std::runtime_error("Capture already has yaw drift correction; use original raw data: " + path);
    const auto q = m.at("quaternion_wxyz").get<std::vector<double>>();
    const auto & expected = quaternions[i];
    if (q.size() != 4)
      throw std::runtime_error("Invalid capture quaternion: " + path);
    const Eigen::Quaterniond saved(q[0], q[1], q[2], q[3]);
    if (!saved.coeffs().allFinite() || saved.norm() < 1e-6 ||
        (saved.normalized().coeffs() - expected.coeffs()).norm() > 1e-8)
      throw std::runtime_error("TXT/JSON quaternion mismatch: " + path);
    for (const auto * key : {"camera_matrix", "distort_coeffs", "R_gimbal2imubody"}) {
      const auto actual = m.at(key).get<std::vector<double>>();
      const auto wanted = config[key].as<std::vector<double>>();
      if (actual.size() != wanted.size())
        throw std::runtime_error(fmt::format("Capture/config mismatch for {}: {}", key, path));
      for (std::size_t j = 0; j < actual.size(); ++j)
        if (!std::isfinite(actual[j]) || std::abs(actual[j] - wanted[j]) >
            1e-9 * std::max(1.0, std::abs(wanted[j])))
          throw std::runtime_error(fmt::format("Capture/config mismatch for {}: {}", key, path));
    }
    for (const auto * key : {"pattern_cols", "pattern_rows", "center_distance_mm"}) {
      const double actual = m.at(key).get<double>(), wanted = config[key].as<double>();
      if (!std::isfinite(actual) || std::abs(actual - wanted) > 1e-9 * std::max(1.0, std::abs(wanted)))
        throw std::runtime_error(fmt::format("Capture/config mismatch for {}: {}", key, path));
    }
    for (const auto * key : {"rotate_180", "flip_vertical"})
      if (m.value(key, false) != config[key].as<bool>(false))
        throw std::runtime_error(fmt::format("Capture/config mismatch for {}: {}", key, path));
    if (m.at("image_width").get<int>() != sizes[i].width ||
        m.at("image_height").get<int>() != sizes[i].height)
      throw std::runtime_error("Capture image dimensions mismatch: " + path);
    const auto & timestamp = m.at("image_time_steady_ns");
    if (!timestamp.is_number_integer())
      throw std::runtime_error("Image timestamp must be integer nanoseconds: " + path);
    const auto ns = timestamp.get<std::int64_t>();
    if (i == 0) first = ns;
    else if (ns <= previous)
      throw std::runtime_error("Image timestamps must be strictly increasing: " + path);
    times.push_back(static_cast<double>((static_cast<long double>(ns) - first) / 1e9L));
    previous = ns;
  }
  return times;
}

std::string result_yaml(
  const std::vector<double> & A, const calibration::VerticalHandeyeResult & result,
  double pitch, double roll, const calibration::YawDriftResult * drift = nullptr)
{
  Eigen::Matrix3d C;
  cv::cv2eigen(result.R_camera2gimbal, C);
  const Eigen::Matrix3d R_gimbal2ideal{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}};
  const Eigen::Vector3d camera_ypr = tools::eulers(R_gimbal2ideal * C, 1, 0, 2) * kRadToDeg;
  const auto & t = result.t_board2world;
  YAML::Emitter out;
  out.SetDoublePrecision(17);
  out << YAML::BeginMap;
  out << YAML::Key << "R_gimbal2imubody" << YAML::Value << YAML::Flow << A;
  out << YAML::Newline << YAML::Newline;
  out << YAML::Comment(fmt::format(
    "相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree",
    camera_ypr[0], camera_ypr[1], camera_ypr[2]));
  out << YAML::Newline << YAML::Comment(fmt::format(
    "标定板姿态约束: yaw{:.2f} (已优化) pitch{:.2f} roll{:.2f} degree；X法线/Z向上",
    result.board_yaw * kRadToDeg, pitch * kRadToDeg, roll * kRadToDeg));
  out << YAML::Newline << YAML::Comment(fmt::format(
    "标定板到世界坐标系原点的水平距离: {:.3f} m", std::hypot(t[0], t[1])));
  out << YAML::Newline << YAML::Comment(fmt::format(
    "约束模型重投影RMS: 初值 {:.4f} px -> 优化后 {:.4f} px",
    result.initial_rms_px, result.rms_px));
  if (drift && drift->accepted) {
    const auto & attempt = drift->attempts.back();
    out << YAML::Newline << YAML::Comment(fmt::format(
      "已联合优化{}次航向零漂；留出RMS {:.4f}/{:.4f} px；末帧修正 {:.4f} degree",
      drift->coefficients_rad.size(), attempt.heldout_rms_px[0], attempt.heldout_rms_px[1],
      drift->correction_rad.back() * kRadToDeg));
    out << YAML::Newline << YAML::Comment(
      "零漂曲线仅用于本批录制；此相机外参不包含运行时IMU漂移补偿，需实机验证");
    out << YAML::Newline << YAML::Comment(fmt::format(
      "子集外参最大差异: {:.4f} degree / {:.4f} m",
      *std::max_element(attempt.rotation_difference_rad.begin(), attempt.rotation_difference_rad.end()) * kRadToDeg,
      *std::max_element(attempt.translation_difference_m.begin(), attempt.translation_difference_m.end())));
    std::string coefficients;
    for (const double value : drift->coefficients_rad) {
      if (!coefficients.empty()) coefficients += ", ";
      coefficients += fmt::format("{:.12g}", value);
    }
    out << YAML::Newline << YAML::Comment(fmt::format(
      "angle(u)=c1*u+...+cd*u^d; u=(t-t_first)/{:.9f}s; coefficients(rad)=[{}]",
      drift->duration_seconds, coefficients));
  }
  out << YAML::Key << "R_camera2gimbal" << YAML::Value << YAML::Flow
      << std::vector<double>(std::begin(result.R_camera2gimbal.val), std::end(result.R_camera2gimbal.val));
  out << YAML::Key << "t_camera2gimbal" << YAML::Value << YAML::Flow
      << std::vector<double>(std::begin(result.t_camera2gimbal.val), std::end(result.t_camera2gimbal.val));
  out << YAML::EndMap;
  if (!out.good()) throw std::runtime_error("Cannot serialize calibration result");
  return out.c_str();
}
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto input_folder = cli.get<std::string>(0);
  const auto config_path = cli.get<std::string>("config-path");
  const auto output_path = cli.get<std::string>("output");
  const bool display = !cli.get<bool>("no-display");
  const double pitch = cli.get<double>("board-pitch") / kRadToDeg;
  const double roll = cli.get<double>("board-roll") / kRadToDeg;
  const double max_rms = cli.get<double>("max-rms");
  const auto yaw_drift_mode = cli.get<std::string>("yaw-drift");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  try {
    if (!std::isfinite(pitch) || !std::isfinite(roll) || !std::isfinite(max_rms) || max_rms <= 0)
      throw std::invalid_argument("Board angles must be finite and max-rms must be positive");
    if (yaw_drift_mode != "auto" && yaw_drift_mode != "off")
      throw std::invalid_argument("yaw-drift must be auto or off");
    if (!output_path.empty() && std::filesystem::exists(output_path))
      throw std::runtime_error("Output already exists; choose a new path: " + output_path);
    const auto yaml = YAML::LoadFile(config_path);
    const cv::Size pattern_size(yaml["pattern_cols"].as<int>(), yaml["pattern_rows"].as<int>());
    const auto points = calibration::vertical_board_points(
      pattern_size, yaml["center_distance_mm"].as<double>() / 1000.0);
    const auto A_values = read_values(yaml, "R_gimbal2imubody", 9);
    const auto K_values = read_values(yaml, "camera_matrix", 9);
    const auto d_values = read_values(yaml, "distort_coeffs", 5);
    const Eigen::Matrix3d A =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(A_values.data());
    if ((A.transpose() * A - Eigen::Matrix3d::Identity()).norm() > 1e-6 ||
        std::abs(A.determinant() - 1.0) > 1e-6)
      throw std::invalid_argument("R_gimbal2imubody must be a proper rotation");
    const cv::Matx33d K(K_values.data());
    const cv::Vec<double, 5> distortion(d_values.data());
    std::vector<calibration::HandeyeView> views;
    std::vector<int> view_ids;
    std::vector<Eigen::Quaterniond> quaternions;
    std::vector<cv::Size> image_sizes;
    int image_count = 0;
    for (int i = 1; ; ++i) {
      const auto img_path = fmt::format("{}/{}.jpg", input_folder, i);
      if (!std::filesystem::exists(img_path)) break;
      auto img = cv::imread(img_path);
      if (img.empty()) throw std::runtime_error("Cannot decode image: " + img_path);
      ++image_count;
      const auto q = read_q(fmt::format("{}/{}.txt", input_folder, i));
      const Eigen::Matrix3d G = A.transpose() * q.toRotationMatrix() * A;
      const Eigen::Vector3d ypr = tools::eulers(G, 2, 1, 0) * kRadToDeg;
      std::vector<cv::Point2f> centers;
      const bool success = cv::findCirclesGrid(img, pattern_size, centers);
      if (display) {
        auto drawing = img.clone();
        tools::draw_text(drawing, fmt::format("yaw   {:.2f}", ypr[0]), {40, 40}, {0, 0, 255});
        tools::draw_text(drawing, fmt::format("pitch {:.2f}", ypr[1]), {40, 80}, {0, 0, 255});
        tools::draw_text(drawing, fmt::format("roll  {:.2f}", ypr[2]), {40, 120}, {0, 0, 255});
        cv::drawChessboardCorners(drawing, pattern_size, centers, success);
        cv::resize(drawing, drawing, {}, 0.5, 0.5);
        cv::imshow("Press any to continue", drawing);
        cv::waitKey(0);
      }
      fmt::print("[{}] {}\n", success ? "success" : "failure", img_path);
      if (!success) continue;
      cv::Matx33d G_cv;
      cv::eigen2cv(G, G_cv);
      views.push_back({G_cv, centers});
      view_ids.push_back(i);
      quaternions.push_back(q);
      image_sizes.push_back(img.size());
    }
    if (display) cv::destroyAllWindows();
    fmt::print("Valid views: {}/{}; fixed board pitch={:.2f}, roll={:.2f} degree\n",
      views.size(), image_count, pitch * kRadToDeg, roll * kRadToDeg);
    auto result = calibration::calibrate_vertical_handeye(points, views, K, distortion, pitch, roll);
    fmt::print(
      "Unconstrained initialization: board pitch={:.3f}, roll={:.3f} degree\n"
      "Constrained reprojection RMS: {:.4f} -> {:.4f} px; LM iterations: {}\n",
      result.unconstrained_board_pitch * kRadToDeg, result.unconstrained_board_roll * kRadToDeg,
      result.initial_rms_px, result.rms_px, result.iterations);
    if (result.unconstrained_converged)
      fmt::print("Unconstrained reprojection RMS (diagnostic only): {:.4f} px\n",
        result.unconstrained_rms_px);
    else
      fmt::print("Unconstrained diagnostic fit did not converge\n");
    calibration::YawDriftResult drift;
    if (yaw_drift_mode == "auto" && result.converged && result.rms_px > max_rms &&
        result.unconstrained_converged && result.unconstrained_rms_px > max_rms) {
      fmt::print("Raw poses exceed the RMS limit; automatically fitting timestamped yaw drift...\n");
      std::fflush(stdout);
      const auto times = read_capture_times(input_folder, view_ids, quaternions, image_sizes, yaml);
      const Eigen::Vector3d axis = A.transpose() * Eigen::Vector3d::UnitZ();
      drift = calibration::calibrate_vertical_handeye_yaw_drift(
        points, views, times, {axis[0], axis[1], axis[2]}, K, distortion, max_rms, pitch, roll);
      for (const auto & attempt : drift.attempts) {
        if (!attempt.converged) {
          fmt::print("Yaw drift degree {}: fit did not converge or is unobservable\n", attempt.degree);
          continue;
        }
        fmt::print("Yaw drift degree {}: RMS {:.4f} px; held-out {:.4f} / {:.4f} px\n",
          attempt.degree, attempt.rms_px, attempt.heldout_rms_px[0], attempt.heldout_rms_px[1]);
      }
      if (!drift.accepted)
        throw std::runtime_error("No yaw drift model passes full/train/held-out RMS checks; no calibration YAML was emitted");
      result = drift.calibration;
      fmt::print("Final optimized reprojection RMS: {:.4f} px; yaw drift degree {}; last correction {:.4f} degree\n",
        result.rms_px, drift.coefficients_rad.size(), drift.correction_rad.back() * kRadToDeg);
    }
    std::vector<std::size_t> worst(views.size());
    std::iota(worst.begin(), worst.end(), 0);
    std::sort(worst.begin(), worst.end(), [&](std::size_t a, std::size_t b) {
      return result.view_rms_px[a] > result.view_rms_px[b];
    });
    fmt::print("Worst views (constrained / single-view PnP RMS):\n");
    for (std::size_t k = 0; k < std::min<std::size_t>(5, worst.size()); ++k) {
      const auto i = worst[k];
      fmt::print("  {}.jpg: {:.3f} / {:.3f} px\n", view_ids[i], result.view_rms_px[i], result.pnp_rms_px[i]);
    }
    std::fflush(stdout);
    if (!result.converged)
      throw std::runtime_error("Optimizer did not converge; no calibration YAML was emitted");
    if (result.rms_px > max_rms) {
      if (result.unconstrained_converged && result.unconstrained_rms_px > max_rms)
        throw std::runtime_error(fmt::format(
          "Reprojection RMS exceeds {:.3f} px even without board-angle constraints "
          "(fixed {:.3f}, free {:.3f} px). Check image/quaternion synchronization, "
          "fixed-board/reference-origin assumptions and the reported views. "
          "No calibration YAML was emitted", max_rms, result.rms_px, result.unconstrained_rms_px));
      else
        throw std::runtime_error(fmt::format(
          "Reprojection RMS {:.3f} px exceeds {:.3f} px; check the actual board pitch/roll, "
          "pose synchronization and world reference. No calibration YAML was emitted",
          result.rms_px, max_rms));
    }
    const auto output = result_yaml(A_values, result, pitch, roll, &drift);
    if (!output_path.empty()) {
      if (std::filesystem::exists(output_path))
        throw std::runtime_error("Output already exists; choose a new path: " + output_path);
      std::ofstream file(output_path);
      if (!(file << output << '\n')) throw std::runtime_error("Cannot write output: " + output_path);
    }
    fmt::print("\n{}\n", output);
    return 0;
  } catch (const std::exception & error) {
    fmt::print(stderr, "Vertical hand-eye calibration failed: {}\n", error.what());
    return 1;
  }
}
