#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <future>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>

#include "io/gimbal/quaternion_interpolator.hpp"
#include "tools/thread_safe_queue.hpp"

namespace
{
using namespace std::chrono_literals;
using Interpolator = io::QuaternionInterpolator;
using Sample = Interpolator::Sample;
using Time = Interpolator::Time;
using Diagnostics = io::QuaternionInterpolationDiagnostics;

void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

Time time(int milliseconds) { return Time{} + std::chrono::milliseconds(milliseconds); }

Sample sample(int milliseconds, double angle, double scale = 1.0)
{
  Eigen::Quaterniond q(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
  q.coeffs() *= scale;
  return {q, time(milliseconds)};
}

void require_angle(const std::optional<Eigen::Quaterniond> & q, double angle)
{
  require(q.has_value(), "Expected an interpolated quaternion");
  require(q->coeffs().allFinite() && std::abs(q->norm() - 1.0) < 1e-12, "Quaternion must be unit and finite");
  const Eigen::Quaterniond expected(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
  require(q->angularDistance(expected) < 1e-12, "Incorrect interpolated rotation");
}

struct Reader
{
  std::deque<Sample> samples;
  int reads = 0;

  std::optional<Sample> operator()()
  {
    ++reads;
    if (samples.empty()) return std::nullopt;
    auto next = samples.front();
    samples.pop_front();
    return next;
  }
};

void test_reuse_and_boundaries()
{
  Interpolator interpolator;
  interpolator.reset(sample(10, 0.0));
  Reader next{{sample(20, 0.1), sample(30, 0.4), sample(40, 0.9)}};
  Diagnostics diagnostics;
  require_angle(interpolator.at(time(10), next, &diagnostics), 0.0);
  require(diagnostics.factor == 0.0 && !diagnostics.extrapolated, "Lower endpoint is not extrapolation");
  require_angle(interpolator.at(time(12), next), 0.02);
  require_angle(interpolator.at(time(18), next, &diagnostics), 0.08);
  require_angle(interpolator.at(time(18), next), 0.08);
  require(diagnostics.lower_time == time(10) && diagnostics.upper_time == time(20), "Lost cached interval");
  require(diagnostics.query_time == time(18) && std::abs(diagnostics.factor - 0.8) < 1e-12, "Incorrect diagnostics");
  require_angle(interpolator.at(time(20), next, &diagnostics), 0.1);
  require(diagnostics.factor == 1.0 && !diagnostics.extrapolated, "Upper endpoint is not extrapolation");
  require(next.reads == 1, "Repeated queries consumed extra samples");
  require_angle(interpolator.at(time(35), next, &diagnostics), 0.65);
  require(diagnostics.lower_time == time(30) && diagnostics.upper_time == time(40), "Did not advance to query interval");
  require(next.reads == 3, "Read past the required interval");
}

void test_invalid_samples()
{
  const Eigen::Quaterniond zero(0, 0, 0, 0);
  const Eigen::Quaterniond nan(std::numeric_limits<double>::quiet_NaN(), 0, 0, 0);
  const Eigen::Quaterniond inf(std::numeric_limits<double>::infinity(), 0, 0, 0);
  const Eigen::Quaterniond tiny(1e-8, 0, 0, 0);
  Interpolator interpolator;
  interpolator.reset({zero, time(0)});
  Reader next{{
    {nan, time(1)}, {tiny, time(2)}, sample(10, 0.0, 2.0),
    {zero, time(11)}, {inf, time(12)}, sample(10, 0.9), sample(9, 0.9),
    sample(20, 0.1, 3.0)}};
  require_angle(interpolator.at(time(15), next), 0.05);
  require(next.samples.empty(), "Invalid or non-increasing sample was used");
}

void test_extrapolation()
{
  Interpolator interpolator;
  interpolator.reset(sample(10, 0.0));
  Reader next{{sample(20, 0.1), sample(30, 0.4)}};
  Diagnostics diagnostics;
  require_angle(interpolator.at(time(5), next, &diagnostics), -0.05);
  require(diagnostics.extrapolated && diagnostics.factor == -0.5, "Missing backward extrapolation diagnostic");
  require_angle(interpolator.at(time(25), next), 0.25);
  require_angle(interpolator.at(time(18), next, &diagnostics), 0.04);
  require(diagnostics.extrapolated && diagnostics.lower_time == time(20), "Out-of-order query must report discarded history");
}

void test_cancellation_and_reset()
{
  Interpolator interpolator;
  Reader next;
  Diagnostics diagnostics;
  diagnostics.factor = 123.0;
  require(!interpolator.at(time(15), next, &diagnostics), "Empty stream must allow cancellation");
  require(diagnostics.factor == 0.0 && diagnostics.upper_time == Time{}, "Cancelled query left stale diagnostics");
  next.samples.push_back(sample(10, 0.0));
  require(!interpolator.at(time(15), next), "Missing upper endpoint must allow cancellation");
  next.samples.push_back(sample(20, 0.1));
  require_angle(interpolator.at(time(15), next), 0.05);
  require(!interpolator.at(time(25), next), "Advancing beyond available data must allow cancellation");
  // Cancellation after promoting the upper endpoint must not leave a zero interval.
  next.samples.push_back(sample(30, 0.4));
  require_angle(interpolator.at(time(20), next, &diagnostics), 0.1);
  require(diagnostics.lower_time == time(20) && diagnostics.upper_time == time(30), "Invalid interval after cancellation");

  interpolator.reset();
  next.samples = {sample(100, 1.0), sample(110, 1.2)};
  require_angle(interpolator.at(time(105), next, &diagnostics), 1.1);
  require(diagnostics.lower_time == time(100), "Reset reused a pre-reconnect endpoint");
  interpolator.reset(sample(200, 2.0));
  next.samples = {sample(210, 2.2)};
  require_angle(interpolator.at(time(205), next), 2.1);
}

void test_interruptible_queue()
{
  Interpolator interpolator;
  interpolator.reset(sample(10, 0.0));
  tools::ThreadSafeQueue<Sample> queue(10);
  std::atomic<bool> cancelled = false;
  std::promise<void> reading;
  auto started = reading.get_future();
  auto result = std::async(std::launch::async, [&] {
    return interpolator.at(time(15), [&]() -> std::optional<Sample> {
      reading.set_value();
      while (!cancelled) {
        Sample value;
        if (queue.pop_for(value, 10ms)) return value;
      }
      return std::nullopt;
    });
  });
  started.wait();
  cancelled = true;
  require(result.wait_for(1s) == std::future_status::ready, "Empty queue ignored cancellation");
  require(!result.get(), "Cancelled queue produced a fabricated quaternion");
}
}  // namespace

int main()
{
  test_reuse_and_boundaries();
  test_invalid_samples();
  test_extrapolation();
  test_cancellation_and_reset();
  test_interruptible_queue();
  std::cout << "quaternion interpolation tests passed\n";
}
