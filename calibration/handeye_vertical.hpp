#ifndef CALIBRATION__HANDEYE_VERTICAL_HPP
#define CALIBRATION__HANDEYE_VERTICAL_HPP

#include <opencv2/core.hpp>
#include <array>
#include <vector>

namespace calibration
{
struct HandeyeView
{
  cv::Matx33d R_gimbal2world;
  std::vector<cv::Point2f> image_points;
};

struct VerticalHandeyeResult
{
  cv::Matx33d R_camera2gimbal;
  cv::Vec3d t_camera2gimbal;  // m
  double board_yaw;          // rad
  cv::Vec3d t_board2world;    // m
  double initial_rms_px;
  double rms_px;
  double unconstrained_board_pitch;  // rad, diagnostic only
  double unconstrained_board_roll;   // rad, diagnostic only
  int iterations;
  bool converged;
  double unconstrained_rms_px = 0.0;  // diagnostic fit with free board pitch/roll
  bool unconstrained_converged = false;
  std::vector<double> view_rms_px;
  std::vector<double> pnp_rms_px;
};

// Same board axes/order as calibrate_robotworld_handeye: X normal, Y left,
// Z up; columns go towards -Y and rows towards -Z. Dimensions are in meters.
std::vector<cv::Point3f> vertical_board_points(cv::Size pattern_size, double spacing_m);

// G = R_gimbal2world is used without inversion or additional world leveling.
// Fit camera extrinsics, board yaw and board position directly to pixels:
// p_camera = C^T * (G^T * (R_board2world * p_board + t_board2world) - t_camera2gimbal).
// R_board2world = Rz(yaw) * Ry(board_pitch) * Rx(board_roll).
// Default board pitch/roll are zero: the board is vertical in the given world.
VerticalHandeyeResult calibrate_vertical_handeye(
  const std::vector<cv::Point3f> & board_points, const std::vector<HandeyeView> & views,
  const cv::Matx33d & camera_matrix, const cv::Vec<double, 5> & distortion,
  double board_pitch = 0.0, double board_roll = 0.0);

struct YawDriftAttempt
{
  int degree = 0;
  double rms_px = 0.0;
  std::array<double, 2> training_rms_px{};
  std::array<double, 2> heldout_rms_px{};
  std::array<double, 2> rotation_difference_rad{};
  std::array<double, 2> translation_difference_m{};
  bool converged = false;
};

struct YawDriftResult
{
  VerticalHandeyeResult calibration;
  bool accepted = false;
  double duration_seconds = 0.0;
  // angle(u) = c1*u + ... + cd*u^d; u is normalized over this recording only.
  std::vector<double> coefficients_rad;
  std::vector<double> correction_rad;
  std::vector<YawDriftAttempt> attempts;
};

// Jointly fit constant extrinsics and at most four yaw-drift coefficients.
// Select the lowest degree passing full/train/held-out RMS limits in both
// alternating-view folds. Each fold initializes exclusively from its training views.
// drift_axis is A^T * (0,0,1), so correction precedes IMU change of basis.
// No input poses are modified; missing/invalid times or insufficient views are rejected.
YawDriftResult calibrate_vertical_handeye_yaw_drift(
  const std::vector<cv::Point3f> & board_points, const std::vector<HandeyeView> & views,
  const std::vector<double> & elapsed_seconds, const cv::Vec3d & drift_axis,
  const cv::Matx33d & camera_matrix, const cv::Vec<double, 5> & distortion,
  double max_rms_px = 3.0, double board_pitch = 0.0, double board_roll = 0.0);
}  // namespace calibration

#endif  // CALIBRATION__HANDEYE_VERTICAL_HPP
