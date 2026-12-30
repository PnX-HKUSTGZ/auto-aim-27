#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

const std::string keys =
  "{help h usage ?  |                                 | 输出命令行参数说明}"
  "{@config-path c  | configs/calibration.yaml        | yaml配置文件路径 }"
  "{output-folder o | assets/calibration_data/default | 输出文件夹路径   }";

void write_q(const std::string q_path, const Eigen::Quaterniond & q)
{
  std::ofstream q_file(q_path);
  Eigen::Vector4d xyzw = q.coeffs();
  // 输出顺序为wxyz
  q_file << fmt::format("{} {} {} {}", xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  q_file.close();
}

void capture_loop(
  const std::string & config_path, const std::string & output_folder)
{
  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;

  // 从配置文件读取标定板参数
  auto yaml = YAML::LoadFile(config_path);
  auto pattern_cols = yaml["pattern_cols"].as<int>();
  auto pattern_rows = yaml["pattern_rows"].as<int>();
  auto center_distance_mm = yaml["center_distance_mm"].as<double>();
  cv::Size pattern_size(pattern_cols, pattern_rows);
  tools::logger()->info("标定板尺寸: {}列{}行, 圆心间距: {}mm", pattern_cols, pattern_rows, center_distance_mm);

  int count = 0;
  while (true) {
    camera.read(img, timestamp);
    io::QuaternionInterpolationDiagnostics interpolation;
    const auto query_started = std::chrono::steady_clock::now();
    Eigen::Quaterniond q = gimbal.q(timestamp, &interpolation);
    const auto feedback_time = std::chrono::steady_clock::now();
    const auto feedback = gimbal.state();

    // 在图像上显示欧拉角，用来判断imuabs系的xyz正方向，同时判断imu是否存在零漂
    auto img_with_ypr = img.clone();
    Eigen::Vector3d zyx = tools::eulers(q, 2, 1, 0) * 57.3;  // degree
    tools::draw_text(img_with_ypr, fmt::format("Z {:.2f}", zyx[0]), {40, 40}, {0, 0, 255});
    tools::draw_text(img_with_ypr, fmt::format("Y {:.2f}", zyx[1]), {40, 80}, {0, 0, 255});
    tools::draw_text(img_with_ypr, fmt::format("X {:.2f}", zyx[2]), {40, 120}, {0, 0, 255});

    std::vector<cv::Point2f> centers_2d;
    auto success = cv::findCirclesGrid(img, pattern_size, centers_2d);  // 对称圆点图案
    cv::drawChessboardCorners(img_with_ypr, pattern_size, centers_2d, success);  // 显示识别结果
    cv::resize(img_with_ypr, img_with_ypr, {}, 0.5, 0.5);  // 显示时缩小图片尺寸

    // 按“s”保存图片和对应四元数，按“q”退出程序
    cv::imshow("Press s to save, q to quit", img_with_ypr);
    auto key = cv::waitKey(1);
    if (key == 'q')
      break;
    else if (key != 's')
      continue;

    // 保存图片和四元数
    count++;
    auto img_path = fmt::format("{}/{}.jpg", output_folder, count);
    auto q_path = fmt::format("{}/{}.txt", output_folder, count);
    cv::imwrite(img_path, img);
    write_q(q_path, q);
    const auto saved_at = std::chrono::steady_clock::now();
    const auto ns = [](const auto & time) {
      return std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
    };
    const auto ms = [](const auto & delta) {
      return std::chrono::duration<double, std::milli>(delta).count();
    };
    // Keep the legacy JPG/TXT pair unchanged; the sidecar exposes host-time
    // pairing and feedback freshness without claiming hardware exposure sync.
    nlohmann::json metadata = {
      {"sample_id", count},
      {"config_path", config_path},
      {"image_timestamp_source", "camera_host_receive_time"},
      {"imu_timestamp_source", "serial_host_header_receive_time"},
      {"image_time_steady_ns", ns(timestamp)},
      {"query_started_steady_ns", ns(query_started)},
      {"imu_lower_time_steady_ns", ns(interpolation.lower_time)},
      {"imu_upper_time_steady_ns", ns(interpolation.upper_time)},
      {"imu_interval_ms", ms(interpolation.upper_time - interpolation.lower_time)},
      {"interpolation_factor", interpolation.factor},
      {"extrapolated", interpolation.extrapolated},
      {"image_age_at_query_ms", ms(query_started - timestamp)},
      {"query_wait_ms", ms(feedback_time - query_started)},
      {"image_age_at_save_ms", ms(saved_at - timestamp)},
      {"quaternion_wxyz", {q.w(), q.x(), q.y(), q.z()}},
      {"imu_ypr_zyx_deg", {zyx[0], zyx[1], zyx[2]}},
      {"feedback_sample_time_steady_ns", ns(feedback_time)},
      {"feedback_timestamp_source", "host_state_snapshot_not_image_synchronized"},
      {"feedback_yaw_deg", feedback.yaw},
      {"feedback_pitch_deg", feedback.pitch},
      {"feedback_yaw_vel_raw", feedback.yaw_vel},
      {"feedback_pitch_vel_raw", feedback.pitch_vel},
      {"board_detected", success},
      {"image_width", img.cols}, {"image_height", img.rows},
      {"exposure_ms", yaml["exposure_ms"].as<double>()},
      {"pattern_cols", pattern_cols}, {"pattern_rows", pattern_rows},
      {"center_distance_mm", center_distance_mm},
      {"camera_matrix", yaml["camera_matrix"].as<std::vector<double>>()},
      {"distort_coeffs", yaml["distort_coeffs"].as<std::vector<double>>()},
      {"R_gimbal2imubody", yaml["R_gimbal2imubody"].as<std::vector<double>>()},
      {"rotate_180", yaml["rotate_180"].as<bool>(false)},
      {"flip_vertical", yaml["flip_vertical"].as<bool>(false)}};
    const auto metadata_path = fmt::format("{}/{}.json", output_folder, count);
    std::ofstream metadata_file(metadata_path);
    if (!(metadata_file << metadata.dump(2) << '\n'))
      tools::logger()->error("Cannot save capture diagnostics: {}", metadata_path);
    if (interpolation.extrapolated)
      tools::logger()->warn("Saved sample {} used IMU extrapolation (factor={:.3f})", count, interpolation.factor);
    tools::logger()->info("[{}] Saved in {}", count, output_folder);
  }

  // 离开该作用域时，camera和gimbal会自动关闭
}

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  auto output_folder = cli.get<std::string>("output-folder");

  // 新建输出文件夹
  std::filesystem::create_directory(output_folder);

  // 主循环，保存图片和对应四元数
  capture_loop(config_path, output_folder);

  tools::logger()->warn("注意四元数输出顺序为wxyz");

  return 0;
}
