#ifndef AUTO_AIM__SENTRY_COMMAND_LOOP_HPP
#define AUTO_AIM__SENTRY_COMMAND_LOOP_HPP

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/planner/planner.hpp"

namespace auto_aim::multithread
{
// One owner of the aiming backend and outgoing commands. Transport and feedback
// remain in sentry; no measured gimbal position is used by this loop.
class SentryCommandLoop
{
public:
  using Clock = std::chrono::steady_clock;
  struct Context
  {
    bool enabled;
    double bullet_speed;
  };
  struct Snapshot
  {
    Plan plan{};
    bool fire_requested = false;
    double bullet_speed = 0;
    double input_age_ms = 0;
    double observation_age_ms = 0;
    double solve_ms = 0;
    int lock_id = -1;
    int aim_point_id = -1;
    std::uint64_t sequence = 0;
    Clock::time_point timestamp{};
    std::string status = "starting";
  };

  SentryCommandLoop(
    const std::string & config_path, std::function<Context()> context,
    std::function<void(const Plan &)> send);
  ~SentryCommandLoop();
  SentryCommandLoop(const SentryCommandLoop &) = delete;
  SentryCommandLoop & operator=(const SentryCommandLoop &) = delete;

  // observation_time is the last successful Tracker update, not its latest prediction.
  void push(
    const std::list<Target> & targets, Clock::time_point frame_time,
    Clock::time_point observation_time);
  Snapshot snapshot() const;
  const std::string & backend() const { return backend_; }

private:
  struct Input
  {
    std::optional<Target> target;
    Clock::time_point frame_time;
    Clock::time_point observation_time;
  };

  std::string backend_;
  std::unique_ptr<Planner> planner_;
  std::unique_ptr<Aimer> aimer_;
  std::function<Context()> context_;
  std::function<void(const Plan &)> send_;
  bool auto_fire_;
  Clock::duration period_, input_timeout_, observation_timeout_;
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Input> latest_;
  Snapshot snapshot_;
  bool stopping_ = false;
  std::uint64_t reset_generation_ = 0;
  std::thread thread_;

  void run();
  void reset();
};
}  // namespace auto_aim::multithread

#endif
