#ifndef IO__QUATERNION_INTERPOLATOR_HPP
#define IO__QUATERNION_INTERPOLATOR_HPP

#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <optional>
#include <tuple>

namespace io
{
struct QuaternionInterpolationDiagnostics
{
  std::chrono::steady_clock::time_point query_time;
  std::chrono::steady_clock::time_point lower_time;
  std::chrono::steady_clock::time_point upper_time;
  double factor = 0.0;
  bool extrapolated = false;
};

// Single-consumer interpolation over a time-ordered stream. Keep both endpoints
// until the query passes the upper endpoint; several image timestamps can fall
// inside the same IMU interval. The owner synchronizes concurrent queries.
class QuaternionInterpolator
{
public:
  using Time = std::chrono::steady_clock::time_point;
  using Sample = std::tuple<Eigen::Quaterniond, Time>;

  void reset(const Sample & sample)
  {
    lower_.reset();
    upper_.reset();
    if (valid(sample)) lower_ = normalized(sample);
  }

  template <typename Reader>
  Eigen::Quaterniond at(
    Time time, Reader && next, QuaternionInterpolationDiagnostics * diagnostics = nullptr)
  {
    if (!lower_) {
      auto sample = next();
      while (!valid(sample)) sample = next();
      lower_ = normalized(sample);
    }
    while (!upper_ || time > std::get<1>(*upper_)) {
      if (upper_) lower_ = upper_;
      auto sample = next();
      while (!valid(sample) || std::get<1>(sample) <= std::get<1>(*lower_)) sample = next();
      upper_ = normalized(sample);
    }

    const auto lower_time = std::get<1>(*lower_);
    const auto upper_time = std::get<1>(*upper_);
    const double interval = std::chrono::duration<double>(upper_time - lower_time).count();
    const double factor = std::chrono::duration<double>(time - lower_time).count() / interval;
    if (diagnostics) *diagnostics = {time, lower_time, upper_time, factor, factor < 0.0 || factor > 1.0};
    // Before the first sample there is no earlier history. Preserve backward
    // extrapolation for this boundary case and expose it in diagnostics.
    return std::get<0>(*lower_).slerp(factor, std::get<0>(*upper_)).normalized();
  }

private:
  std::optional<Sample> lower_, upper_;

  static bool valid(const Sample & sample)
  {
    const auto & q = std::get<0>(sample);
    const double norm = q.norm();
    return q.coeffs().allFinite() && std::isfinite(norm) && norm > 1e-6;
  }

  static Sample normalized(const Sample & sample)
  {
    return {std::get<0>(sample).normalized(), std::get<1>(sample)};
  }
};
}  // namespace io

#endif  // IO__QUATERNION_INTERPOLATOR_HPP
