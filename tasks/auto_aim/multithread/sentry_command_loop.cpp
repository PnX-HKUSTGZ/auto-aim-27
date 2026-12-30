#include "sentry_command_loop.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace auto_aim::multithread
{
namespace
{
bool finite(const Plan & p)
{
  return std::isfinite(p.yaw) && std::isfinite(p.yaw_vel) && std::isfinite(p.yaw_acc) &&
         std::isfinite(p.pitch) && std::isfinite(p.pitch_vel) && std::isfinite(p.pitch_acc);
}
}  // namespace

SentryCommandLoop::SentryCommandLoop(
  const std::string & config_path, std::function<Context()> context,
  std::function<void(const Plan &)> send)
: context_(std::move(context)), send_(std::move(send))
{
  const auto yaml = tools::load(config_path);
  const auto config =
    yaml["sentry_command"] ? yaml["sentry_command"] : YAML::Node(YAML::NodeType::Map);
  backend_ = config["backend"].as<std::string>("planner");
  const double rate = config["rate_hz"].as<double>(100);
  const double input_ms = config["input_timeout_ms"].as<double>(100);
  const double observation_ms = config["observation_timeout_ms"].as<double>(100);
  if (
    !std::isfinite(rate) || rate <= 0 || rate > 1000 || !std::isfinite(input_ms) || input_ms <= 0 ||
    !std::isfinite(observation_ms) || observation_ms <= 0) {
    throw std::invalid_argument("Invalid sentry_command rate or timeout");
  }
  if (!context_ || !send_) throw std::invalid_argument("Missing sentry command callbacks");
  period_ = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1 / rate));
  input_timeout_ = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double, std::milli>(input_ms));
  observation_timeout_ = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double, std::milli>(observation_ms));
  auto_fire_ = yaml["auto_fire"].as<bool>();
  if (backend_ == "planner")
    planner_ = std::make_unique<Planner>(config_path);
  else if (backend_ == "aimer")
    aimer_ = std::make_unique<Aimer>(config_path);
  else
    throw std::invalid_argument("sentry_command.backend must be planner or aimer");
  tools::logger()->info(
    "[sentry] {} command loop: {} Hz, input timeout {} ms, observation timeout {} ms", backend_,
    rate, input_ms, observation_ms);
  thread_ = std::thread(&SentryCommandLoop::run, this);
}

SentryCommandLoop::~SentryCommandLoop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  cv_.notify_one();
  if (thread_.joinable()) thread_.join();
}

void SentryCommandLoop::push(
  const std::list<Target> & targets, Clock::time_point frame_time,
  Clock::time_point observation_time)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Preserve a loss/reset event even if a new frame replaces it before the next tick.
  if (
    targets.empty() || (latest_ && latest_->target &&
                        (latest_->target->name != targets.front().name ||
                         latest_->target->armor_type != targets.front().armor_type)))
    ++reset_generation_;
  latest_ = Input{
    targets.empty() ? std::nullopt : std::make_optional(targets.front()), frame_time,
    observation_time};
}

SentryCommandLoop::Snapshot SentryCommandLoop::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

void SentryCommandLoop::reset()
{
  if (planner_) planner_->reset();
  if (aimer_) aimer_->reset();
}

void SentryCommandLoop::run()
{
  auto next_tick = Clock::now();
  auto accept_after = Clock::time_point::min();
  std::uint64_t handled_reset = 0;
  bool was_enabled = false;
  try {
    while (!tools::exit_requested()) {
      std::optional<Input> input;
      std::uint64_t generation;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_until(lock, next_tick, [this] { return stopping_; });
        if (stopping_) break;
        input = latest_;
        generation = reset_generation_;
      }
      const auto started = Clock::now();
      const auto context = context_();
      Snapshot result;
      result.bullet_speed = context.bullet_speed;
      if (context.enabled && !was_enabled) accept_after = started;
      // A mode exit also discards the old snapshot: resuming requires a new frame.
      if (!context.enabled) {
        accept_after = started;
        std::lock_guard<std::mutex> lock(mutex_);
        latest_.reset();
      }
      if (!context.enabled || context.enabled != was_enabled || generation != handled_reset)
        reset();
      was_enabled = context.enabled;
      handled_reset = generation;

      auto input_status = [&](Clock::time_point now) -> std::string {
        if (!input || input->frame_time <= accept_after) return "no_input";
        result.input_age_ms =
          std::chrono::duration<double, std::milli>(now - input->frame_time).count();
        if (input->frame_time > now || now - input->frame_time >= input_timeout_)
          return "expired_input";
        if (!input->target) return "no_target";
        if (input->observation_time == Clock::time_point{}) return "no_observation";
        result.observation_age_ms =
          std::chrono::duration<double, std::milli>(now - input->observation_time).count();
        if (input->observation_time > now || now - input->observation_time >= observation_timeout_)
          return "expired_observation";
        return "ready";
      };

      result.status = context.enabled ? input_status(started) : "idle";
      if (
        result.status == "ready" &&
        (!std::isfinite(context.bullet_speed) || context.bullet_speed <= 0)) {
        result.status = "invalid_bullet_speed";
      }
      if (result.status == "ready") {
        if (planner_) {
          result.plan = planner_->plan(input->target, context.bullet_speed);
          result.lock_id = planner_->lock_id();
          result.aim_point_id = planner_->aim_point_id();
        } else {
          const auto command =
            aimer_->aim({*input->target}, input->frame_time, context.bullet_speed);
          result.plan.control = command.control;
          result.plan.yaw = result.plan.target_yaw = command.yaw;
          result.plan.pitch = result.plan.target_pitch = command.pitch;
          // Aimer comparison uses the same non-feedback gate; Shooter requires measured yaw.
          result.plan.fire = command.control && aimer_->debug_aim_point.valid;
        }
        result.fire_requested = result.plan.fire;
        result.solve_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
        result.status = input_status(Clock::now());
        if (!result.plan.control || !finite(result.plan)) result.status = "invalid_plan";
      }
      // Check mode, loss and shutdown again after a potentially slow solve.
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_ || tools::exit_requested()) break;
        if (generation != reset_generation_) result.status = "input_reset";
      }
      if (!context_().enabled) {
        result.status = "idle";
        accept_after = Clock::now();
        was_enabled = false;
      }
      if (result.status != "ready") {
        result.plan = {};
        reset();
        result.lock_id = result.aim_point_id = -1;
      } else {
        result.plan.fire = result.plan.fire && auto_fire_;
        if (!auto_fire_) result.status = "auto_fire_disabled";
      }
      send_(result.plan);
      result.timestamp = Clock::now();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        result.sequence = snapshot_.sequence + 1;
        snapshot_ = std::move(result);
      }
      next_tick += period_;
      // Skip missed ticks instead of issuing a burst to catch up.
      if (next_tick < Clock::now()) next_tick = Clock::now() + period_;
    }
  } catch (const std::exception & error) {
    tools::logger()->error("[sentry] Command loop stopped: {}", error.what());
  }
  reset();
  try {
    send_(Plan{});
  } catch (const std::exception & error) {
    tools::logger()->error("[sentry] Cannot submit final stop command: {}", error.what());
  }
  std::lock_guard<std::mutex> lock(mutex_);
  snapshot_.plan = {};
  snapshot_.lock_id = snapshot_.aim_point_id = -1;
  snapshot_.timestamp = Clock::now();
  snapshot_.status = "stopped";
  ++snapshot_.sequence;
}
}  // namespace auto_aim::multithread
