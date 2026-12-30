#include "handeye_vertical.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

namespace calibration
{
namespace
{
constexpr int kParameterCount = 10;
constexpr int kFreeBoardParameterCount = kParameterCount + 2;
constexpr int kMaxIterations = 200;
constexpr int kMaxDriftDegree = 4;

bool converged(int iterations)
{
  return iterations >= 0 && iterations < kMaxIterations;
}

// Keep ascending powers and accumulation order identical in fitting and correction.
double drift_angle(const double * coefficients, int degree, double time)
{
  double angle = 0.0, power = time;
  for (int k = 0; k < degree; ++k) {
    angle += coefficients[k] * power;
    power *= time;
  }
  return angle;
}

cv::Matx33d rotation(const cv::Vec3d & rvec)
{
  cv::Matx33d result;
  cv::Rodrigues(rvec, result);
  return result;
}

cv::Matx33d as_rotation(const cv::Mat & matrix)
{
  cv::Matx33d result;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) result(r, c) = matrix.at<double>(r, c);
  return result;
}

cv::Vec3d as_vector(const cv::Mat & vector)
{
  return {vector.at<double>(0), vector.at<double>(1), vector.at<double>(2)};
}

cv::Matx33d mean_rotation(const std::vector<cv::Matx33d> & rotations)
{
  cv::Matx33d sum = cv::Matx33d::zeros();
  for (const auto & R : rotations) sum += R;
  cv::SVD svd(cv::Mat(sum), cv::SVD::FULL_UV);
  cv::Mat result = svd.u * svd.vt;
  if (cv::determinant(result) < 0.0) {
    svd.u.col(2) *= -1.0;
    result = svd.u * svd.vt;
  }
  return as_rotation(result);
}

cv::Matx33d board_rotation(double yaw, double pitch, double roll)
{
  return rotation({0, 0, yaw}) * rotation({0, pitch, 0}) * rotation({roll, 0, 0});
}

struct Initialization
{
  std::vector<cv::Mat> rvecs, tvecs;
  cv::Matx33d board_rotation;
  cv::Mat parameters;
};

Initialization initialize(
  const std::vector<cv::Point3f> & points, const std::vector<HandeyeView> & views,
  const cv::Matx33d & K, const cv::Vec<double, 5> & distortion, bool drift_fit = false)
{
  Initialization initial;
  std::vector<cv::Mat> gr, gt, br;
  std::vector<cv::Matx33d> board_poses;
  for (const auto & view : views) {
    cv::Mat rvec, tvec, R;
    if (!cv::solvePnP(points, view.image_points, K, distortion, rvec, tvec, false, cv::SOLVEPNP_IPPE))
      throw std::runtime_error(
        drift_fit ? "Cannot initialize yaw drift fit with IPPE" : "Cannot initialize board pose with IPPE");
    cv::Rodrigues(rvec, R);
    gr.emplace_back(view.R_gimbal2world);
    gt.push_back(cv::Mat::zeros(3, 1, CV_64F));
    // Preserve each path's original OpenCV hand-eye input representation.
    br.push_back(drift_fit ? R : rvec);
    initial.rvecs.push_back(rvec);
    initial.tvecs.push_back(tvec);
    board_poses.push_back(as_rotation(R));
  }
  cv::Mat C_mat, tc_mat;
  cv::calibrateHandEye(gr, gt, br, initial.tvecs, C_mat, tc_mat);
  if (!drift_fit && (!cv::checkRange(C_mat) || !cv::checkRange(tc_mat)))
    throw std::runtime_error("Non-finite hand-eye initialization");
  const auto C = as_rotation(C_mat);
  const auto tc = as_vector(tc_mat);
  std::vector<cv::Matx33d> boards;
  cv::Vec3d tb(0, 0, 0);
  for (std::size_t i = 0; i < views.size(); ++i) {
    const auto & G = views[i].R_gimbal2world;
    boards.push_back(G * C * board_poses[i]);
    tb += G * (C * as_vector(initial.tvecs[i]) + tc);
  }
  tb *= 1.0 / views.size();
  initial.board_rotation = mean_rotation(boards);
  const auto & B = initial.board_rotation;
  cv::Vec3d rvec;
  cv::Rodrigues(C, rvec);
  initial.parameters = (cv::Mat_<double>(kParameterCount, 1) <<
    rvec[0], rvec[1], rvec[2], tc[0], tc[1], tc[2],
    std::atan2(B(1, 0), B(0, 0)), tb[0], tb[1], tb[2]);
  return initial;
}

void validate(
  const std::vector<cv::Point3f> & points, const std::vector<HandeyeView> & views,
  const cv::Matx33d & K, const cv::Vec<double, 5> & distortion, double pitch, double roll)
{
  if (views.size() < 3 || points.size() < 4)
    throw std::invalid_argument("Need at least 3 valid views and 4 board points");
  if (!cv::checkRange(cv::Mat(K)) || K(0, 0) <= 0 || K(1, 1) <= 0 ||
      !cv::checkRange(cv::Mat(distortion)) || !std::isfinite(pitch) || !std::isfinite(roll))
    throw std::invalid_argument("Invalid camera intrinsics or board angles");
  for (const auto & p : points)
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
      throw std::invalid_argument("Non-finite board point");

  cv::Mat motions(3, static_cast<int>(views.size()) - 1, CV_64F);
  for (std::size_t i = 0; i < views.size(); ++i) {
    const auto & view = views[i];
    const auto & R = view.R_gimbal2world;
    if (!cv::checkRange(cv::Mat(R)) || cv::norm(cv::Mat(R.t() * R - cv::Matx33d::eye())) > 1e-6 ||
        std::abs(cv::determinant(cv::Mat(R)) - 1.0) > 1e-6)
      throw std::invalid_argument("Invalid gimbal rotation");
    if (view.image_points.size() != points.size())
      throw std::invalid_argument("Board/image point count mismatch");
    for (const auto & p : view.image_points)
      if (!std::isfinite(p.x) || !std::isfinite(p.y))
        throw std::invalid_argument("Non-finite image point");
    if (i == 0) continue;
    cv::Vec3d rvec;
    cv::Rodrigues(views.front().R_gimbal2world.t() * R, rvec);
    for (int r = 0; r < 3; ++r) motions.at<double>(r, i - 1) = rvec[r];
  }
  cv::Mat singular_values;
  cv::SVD::compute(motions, singular_values);
  if (singular_values.at<double>(1) < 1e-4 ||
      singular_values.at<double>(1) < 1e-3 * singular_values.at<double>(0))
    throw std::invalid_argument("Insufficient rotation excitation: move both yaw and pitch");
}

class Reprojection : public cv::LMSolver::Callback
{
public:
  Reprojection(
    const std::vector<cv::Point3f> & points, const std::vector<HandeyeView> & views,
    const cv::Matx33d & K, const cv::Vec<double, 5> & distortion, double pitch, double roll,
    bool free_board = false, const std::vector<double> & normalized_time = {},
    cv::Vec3d drift_axis = {0, 0, 1})
  : points_(points), views_(views), K_(K), distortion_(distortion), pitch_(pitch), roll_(roll),
    free_board_(free_board), time_(normalized_time), drift_axis_(drift_axis)
  {
    for (const auto & p : points) projection_points_.emplace_back(p.x, p.y, p.z);
  }

  bool residual(const cv::Mat & parameters, cv::Mat & error, bool * positive_depth = nullptr) const
  {
    if (!cv::checkRange(parameters)) return false;
    const auto * x = parameters.ptr<double>();
    const auto C = rotation({x[0], x[1], x[2]});
    const cv::Vec3d tc(x[3], x[4], x[5]);
    const auto B = board_rotation(x[6], free_board_ ? x[7] : pitch_, free_board_ ? x[8] : roll_);
    const int position_offset = free_board_ ? 9 : 7;
    const cv::Vec3d tb(x[position_offset], x[position_offset + 1], x[position_offset + 2]);
    error.create(static_cast<int>(2 * points_.size() * views_.size()), 1, CV_64F);
    if (positive_depth) *positive_depth = true;
    int offset = 0;
    for (std::size_t i = 0; i < views_.size(); ++i) {
      const auto & view = views_[i];
      auto G = view.R_gimbal2world;
      if (!time_.empty()) {
        const int drift_offset = position_offset + 3;
        const double angle = drift_angle(x + drift_offset, parameters.rows - drift_offset, time_[i]);
        G = rotation(drift_axis_ * angle) * G;
      }
      const cv::Matx33d R = C.t() * G.t() * B;
      const cv::Vec3d t = C.t() * (G.t() * tb - tc);
      cv::Vec3d rvec;
      cv::Rodrigues(R, rvec);
      std::vector<cv::Point2d> projected;
      cv::projectPoints(projection_points_, rvec, t, K_, distortion_, projected);
      for (std::size_t j = 0; j < points_.size(); ++j) {
        const auto & p = points_[j];
        const double z = (R * cv::Vec3d(p.x, p.y, p.z) + t)[2];
        if (!std::isfinite(z) || z <= 0.0) {
          if (positive_depth) *positive_depth = false;
          // A finite penalty lets LM reject trial steps crossing the camera plane.
          error.at<double>(offset++) = 1e6 + std::abs(z) * 1e3;
          error.at<double>(offset++) = 1e6 + std::abs(z) * 1e3;
        } else {
          error.at<double>(offset++) = projected[j].x - view.image_points[j].x;
          error.at<double>(offset++) = projected[j].y - view.image_points[j].y;
        }
      }
    }
    return cv::checkRange(error);
  }

  bool compute(cv::InputArray input, cv::OutputArray error, cv::OutputArray jacobian) const override
  {
    const cv::Mat parameters = input.getMat();
    cv::Mat residuals;
    if (!residual(parameters, residuals)) return false;
    residuals.copyTo(error);
    if (!jacobian.needed()) return true;
    const int parameter_count = static_cast<int>(parameters.total());
    jacobian.create(residuals.rows, parameter_count, CV_64F);
    cv::Mat J = jacobian.getMat();
    for (int k = 0; k < parameter_count; ++k) {
      cv::Mat plus = parameters.clone(), minus = parameters.clone(), ep, em;
      // Double projections preserve the small central differences.
      const double step = 1e-5 * std::max(1.0, std::abs(parameters.at<double>(k)));
      plus.at<double>(k) += step;
      minus.at<double>(k) -= step;
      if (!residual(plus, ep) || !residual(minus, em)) return false;
      cv::Mat column = (ep - em) / (2.0 * step);
      column.copyTo(J.col(k));
    }
    return true;
  }

private:
  const std::vector<cv::Point3f> & points_;
  std::vector<cv::Point3d> projection_points_;
  const std::vector<HandeyeView> & views_;
  cv::Matx33d K_;
  cv::Vec<double, 5> distortion_;
  double pitch_, roll_;
  bool free_board_;
  std::vector<double> time_;
  cv::Vec3d drift_axis_;
};

// Pixel derivatives for rotations, translations and board heading have very
// different scales. Optimize normalized increments around a physical pose,
// rather than relying on LM damping in mixed radians/meters coordinates.
class ScaledReprojection : public cv::LMSolver::Callback
{
public:
  ScaledReprojection(const cv::Ptr<Reprojection> & cost, const cv::Mat & initial)
  : cost_(cost), initial_(initial.clone()), scale_(initial.rows, 1, CV_64F)
  {
    cv::Mat error, J;
    if (!cost_->compute(initial_, error, J)) throw std::runtime_error("Invalid initial Jacobian");
    for (int k = 0; k < initial.rows; ++k)
      scale_.at<double>(k) = 1.0 / std::max(1e-12, cv::norm(J.col(k)));
  }

  cv::Mat physical(const cv::Mat & increments) const
  {
    return initial_ + increments.mul(scale_);
  }

  bool compute(cv::InputArray input, cv::OutputArray error, cv::OutputArray jacobian) const override
  {
    const cv::Mat parameters = physical(input.getMat());
    if (!cost_->compute(parameters, error, jacobian)) return false;
    if (jacobian.needed()) {
      cv::Mat J = jacobian.getMat();
      for (int k = 0; k < parameters.rows; ++k) J.col(k) *= scale_.at<double>(k);
    }
    return true;
  }

private:
  cv::Ptr<Reprojection> cost_;
  cv::Mat initial_, scale_;
};

int optimize(const cv::Ptr<Reprojection> & cost, cv::Mat & parameters)
{
  auto scaled = cv::makePtr<ScaledReprojection>(cost, parameters);
  cv::Mat increments = cv::Mat::zeros(parameters.rows, 1, CV_64F);
  auto lm = cv::LMSolver::create(scaled, kMaxIterations, 1e-8);
  const int iterations = lm->run(increments);
  parameters = scaled->physical(increments);
  return iterations;
}
}  // namespace

std::vector<cv::Point3f> vertical_board_points(cv::Size size, double spacing_m)
{
  if (size.width < 2 || size.height < 2 || !std::isfinite(spacing_m) || spacing_m <= 0.0)
    throw std::invalid_argument("Invalid board dimensions or spacing");
  std::vector<cv::Point3f> points;
  for (int i = 0; i < size.height; ++i)
    for (int j = 0; j < size.width; ++j)
      points.emplace_back(
        0.0f, static_cast<float>((-j + 0.5 * size.width) * spacing_m),
        static_cast<float>((-i + 0.5 * size.height) * spacing_m));
  return points;
}

VerticalHandeyeResult calibrate_vertical_handeye(
  const std::vector<cv::Point3f> & points, const std::vector<HandeyeView> & views,
  const cv::Matx33d & K, const cv::Vec<double, 5> & distortion, double pitch, double roll)
{
  validate(points, views, K, distortion, pitch, roll);
  const auto initial = initialize(points, views, K, distortion);
  const auto & rvecs = initial.rvecs;
  const auto & tvecs = initial.tvecs;
  const auto & B = initial.board_rotation;
  cv::Mat parameters = initial.parameters;
  const double yaw = parameters.at<double>(6);
  auto cost = cv::makePtr<Reprojection>(points, views, K, distortion, pitch, roll);
  cv::Mat initial_error;
  if (!cost->residual(parameters, initial_error))
    throw std::runtime_error("Invalid initial reprojection");

  // If the unconstrained board is tilted, simply zeroing its pitch/roll can
  // put the initial pixels far away. Build a second seed that already honors
  // the board constraint, then solve both translations linearly in meters.
  std::vector<cv::Matx33d> constrained_cameras;
  const auto constrained_board = board_rotation(yaw, pitch, roll);
  for (std::size_t i = 0; i < views.size(); ++i) {
    cv::Matx33d R;
    cv::Rodrigues(rvecs[i], R);
    constrained_cameras.push_back(views[i].R_gimbal2world.t() * constrained_board * R.t());
  }
  const auto constrained_C = mean_rotation(constrained_cameras);
  cv::Mat translations(static_cast<int>(3 * views.size()), 6, CV_64F, cv::Scalar(0));
  cv::Mat rhs(static_cast<int>(3 * views.size()), 1, CV_64F);
  for (std::size_t i = 0; i < views.size(); ++i) {
    const auto & G = views[i].R_gimbal2world;
    const cv::Vec3d b = -(G * constrained_C * as_vector(tvecs[i]));
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) translations.at<double>(3 * i + r, c) = G(r, c);
      translations.at<double>(3 * i + r, r + 3) = -1.0;
      rhs.at<double>(3 * i + r) = b[r];
    }
  }
  cv::Mat positions;
  if (cv::solve(translations, rhs, positions, cv::DECOMP_SVD)) {
    cv::Vec3d rvec;
    cv::Rodrigues(constrained_C, rvec);
    cv::Mat alternative = (cv::Mat_<double>(kParameterCount, 1) <<
      rvec[0], rvec[1], rvec[2], positions.at<double>(0), positions.at<double>(1),
      positions.at<double>(2), yaw, positions.at<double>(3), positions.at<double>(4),
      positions.at<double>(5));
    cv::Mat error;
    bool positive_depth = false;
    if (cost->residual(alternative, error, &positive_depth) && positive_depth &&
        cv::norm(error) < cv::norm(initial_error)) {
      parameters = alternative;
      initial_error = error;
    }
  }
  const double initial_rms = cv::norm(initial_error) / std::sqrt(initial_error.rows / 2.0);
  const int iterations = optimize(cost, parameters);
  cv::Mat final_error;
  bool positive_depth = false;
  if (!cost->residual(parameters, final_error, &positive_depth) || !positive_depth ||
      cv::norm(final_error) > cv::norm(initial_error) + 1e-6)
    throw std::runtime_error("Constrained optimization failed or put points behind the camera");
  const auto * x = parameters.ptr<double>();
  VerticalHandeyeResult result{
    rotation({x[0], x[1], x[2]}), {x[3], x[4], x[5]},
    std::atan2(std::sin(x[6]), std::cos(x[6])), {x[7], x[8], x[9]}, initial_rms,
    cv::norm(final_error) / std::sqrt(final_error.rows / 2.0),
    std::atan2(-B(2, 0), std::hypot(B(0, 0), B(1, 0))),
    std::atan2(B(2, 1), B(2, 2)), iterations,
    converged(iterations)};

  // Separate wrong board/world angle constraints from inconsistent image/pose
  // pairs. This diagnostic never replaces the constrained calibration result.
  auto free_cost = cv::makePtr<Reprojection>(points, views, K, distortion, pitch, roll, true);
  cv::Mat free_parameters = (cv::Mat_<double>(kFreeBoardParameterCount, 1) <<
    x[0], x[1], x[2], x[3], x[4], x[5], x[6], pitch, roll, x[7], x[8], x[9]);
  cv::Mat free_error;
  if (free_cost->residual(free_parameters, free_error)) {
    const int free_iterations = optimize(free_cost, free_parameters);
    bool positive = false;
    if (free_cost->residual(free_parameters, free_error, &positive) && positive) {
      result.unconstrained_rms_px = cv::norm(free_error) / std::sqrt(free_error.rows / 2.0);
      result.unconstrained_converged = converged(free_iterations);
    }
  }
  const int rows_per_view = static_cast<int>(points.size() * 2);
  for (std::size_t i = 0; i < views.size(); ++i) {
    const cv::Mat errors = final_error.rowRange(rows_per_view * i, rows_per_view * (i + 1));
    result.view_rms_px.push_back(cv::norm(errors) / std::sqrt(points.size()));
    std::vector<cv::Point2f> projected;
    cv::projectPoints(points, rvecs[i], tvecs[i], K, distortion, projected);
    double squared_error = 0.0;
    for (std::size_t j = 0; j < points.size(); ++j) {
      const auto delta = projected[j] - views[i].image_points[j];
      squared_error += delta.dot(delta);
    }
    result.pnp_rms_px.push_back(std::sqrt(squared_error / points.size()));
  }
  return result;
}

YawDriftResult calibrate_vertical_handeye_yaw_drift(
  const std::vector<cv::Point3f> & points, const std::vector<HandeyeView> & views,
  const std::vector<double> & elapsed_seconds, const cv::Vec3d & drift_axis,
  const cv::Matx33d & K, const cv::Vec<double, 5> & distortion,
  double max_rms_px, double pitch, double roll)
{
  validate(points, views, K, distortion, pitch, roll);
  if (views.size() < 12 || elapsed_seconds.size() != views.size())
    throw std::invalid_argument("Yaw drift recovery needs at least 12 views with image timestamps");
  if (!std::isfinite(max_rms_px) || max_rms_px <= 0 ||
      !cv::checkRange(cv::Mat(drift_axis)) || std::abs(cv::norm(drift_axis) - 1.0) > 1e-6)
    throw std::invalid_argument("Invalid yaw drift axis or RMS limit");
  for (std::size_t i = 0; i < elapsed_seconds.size(); ++i)
    if (!std::isfinite(elapsed_seconds[i]) ||
        (i && elapsed_seconds[i] <= elapsed_seconds[i - 1]))
      throw std::invalid_argument("Image timestamps must be finite and strictly increasing");
  const double duration = elapsed_seconds.back() - elapsed_seconds.front();
  if (!std::isfinite(duration) || duration <= 0)
    throw std::invalid_argument("Invalid recording duration");
  std::vector<double> time;
  for (const double t : elapsed_seconds) time.push_back((t - elapsed_seconds.front()) / duration);

  // Use the same recording clock normalization in both folds. Only the poses
  // and pixels of a fold's training subset enter its initialization and fit.
  std::array<std::vector<HandeyeView>, 3> subsets;
  std::array<std::vector<double>, 3> times;
  subsets[0] = views;
  times[0] = time;
  for (std::size_t i = 0; i < views.size(); ++i) {
    const int fold = 1 + i % 2;
    subsets[fold].push_back(views[i]);
    times[fold].push_back(time[i]);
  }
  std::array<cv::Mat, 3> seeds;
  for (int j = 0; j < 3; ++j) {
    validate(points, subsets[j], K, distortion, pitch, roll);
    seeds[j] = initialize(points, subsets[j], K, distortion, true).parameters;
  }

  YawDriftResult output;
  output.duration_seconds = duration;
  for (int degree = 1; degree <= kMaxDriftDegree; ++degree) {
    YawDriftAttempt attempt;
    attempt.degree = degree;
    attempt.converged = true;
    std::array<cv::Mat, 3> parameters, all_errors;
    for (int j = 0; j < 3; ++j) {
      cv::Mat x = cv::Mat::zeros(kParameterCount + degree, 1, CV_64F);
      seeds[j].copyTo(x.rowRange(0, kParameterCount));
      auto cost = cv::makePtr<Reprojection>(
        points, subsets[j], K, distortion, pitch, roll, false, times[j], drift_axis);
      const int iterations = optimize(cost, x);
      cv::Mat errors, J;
      bool positive = false;
      const bool valid_fit = cost->residual(x, errors, &positive);
      bool observable = false;
      if (valid_fit && positive && cost->compute(x, errors, J)) {
        cv::Mat singular;
        cv::SVD::compute(J, singular);
        observable = singular.at<double>(singular.rows - 1) > singular.at<double>(0) * 1e-10;
      }
      if (!valid_fit || !positive || !observable || !converged(iterations)) {
        attempt.converged = false;
        break;
      }
      auto full_cost = cv::makePtr<Reprojection>(
        points, views, K, distortion, pitch, roll, false, time, drift_axis);
      if (!full_cost->residual(x, all_errors[j], &positive) || !positive) {
        attempt.converged = false;
        break;
      }
      parameters[j] = x;
    }
    if (!attempt.converged) {
      output.attempts.push_back(attempt);
      continue;
    }
    attempt.rms_px = cv::norm(all_errors[0]) / std::sqrt(points.size() * views.size());
    const int rows_per_view = static_cast<int>(2 * points.size());
    bool accepted = attempt.rms_px <= max_rms_px;
    for (int fold = 0; fold < 2; ++fold) {
      double train_squared = 0.0, test_squared = 0.0;
      std::size_t train_count = 0, test_count = 0;
      for (std::size_t i = 0; i < views.size(); ++i) {
        const auto error = all_errors[fold + 1].rowRange(rows_per_view * i, rows_per_view * (i + 1));
        const double squared = error.dot(error);
        if (i % 2 == static_cast<std::size_t>(fold)) {
          train_squared += squared;
          ++train_count;
        } else {
          test_squared += squared;
          ++test_count;
        }
      }
      attempt.training_rms_px[fold] = std::sqrt(train_squared / (points.size() * train_count));
      attempt.heldout_rms_px[fold] = std::sqrt(test_squared / (points.size() * test_count));
      const auto & x = parameters[fold + 1];
      const auto & full = parameters[0];
      cv::Vec3d difference;
      cv::Rodrigues(rotation({x.at<double>(0), x.at<double>(1), x.at<double>(2)}) *
        rotation({full.at<double>(0), full.at<double>(1), full.at<double>(2)}).t(), difference);
      attempt.rotation_difference_rad[fold] = cv::norm(difference);
      attempt.translation_difference_m[fold] = cv::norm(x.rowRange(3, 6) - full.rowRange(3, 6));
      accepted = accepted && attempt.training_rms_px[fold] <= max_rms_px &&
        attempt.heldout_rms_px[fold] <= max_rms_px;
    }
    output.attempts.push_back(attempt);
    if (!accepted) continue;

    const auto & x = parameters[0];
    std::vector<HandeyeView> corrected = views;
    for (int j = 0; j < degree; ++j)
      output.coefficients_rad.push_back(x.at<double>(kParameterCount + j));
    for (std::size_t i = 0; i < views.size(); ++i) {
      const double angle = drift_angle(output.coefficients_rad.data(), degree, time[i]);
      output.correction_rad.push_back(angle);
      corrected[i].R_gimbal2world = rotation(drift_axis * angle) * views[i].R_gimbal2world;
    }
    // Re-run the existing solver on corrected poses. Its original convergence,
    // cheirality and fixed-board checks still govern the final emitted YAML.
    output.calibration = calibrate_vertical_handeye(points, corrected, K, distortion, pitch, roll);
    output.accepted = output.calibration.converged && output.calibration.rms_px <= max_rms_px;
    if (output.accepted) return output;
    output.coefficients_rad.clear();
    output.correction_rad.clear();
  }
  return output;
}
}  // namespace calibration
