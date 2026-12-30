// Lifecycle checks only: no images, recordings, simulated targets, or hardware.
#include "tasks/auto_aim/multithread/sentry_command_loop.hpp"

#include <atomic>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

using Loop = auto_aim::multithread::SentryCommandLoop;
using namespace std::chrono_literals;

void require(bool condition, const char * message)
{
  if (!condition) throw std::runtime_error(message);
}

void wait_status(Loop & loop, const std::string & expected)
{
  const auto deadline = Loop::Clock::now() + 2s;
  while (Loop::Clock::now() < deadline) {
    if (loop.snapshot().status == expected) return;
    std::this_thread::sleep_for(1ms);
  }
  throw std::runtime_error("Expected " + expected + ", got " + loop.snapshot().status);
}

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "Usage: sentry_command_loop_test configs/sentry.yaml\n";
    return 1;
  }
  try {
    std::atomic<bool> enabled{false};
    std::atomic<int> sends{0};
    std::atomic<bool> unexpected_command{false};
    auto send = [&](const auto_aim::Plan & p) {
      if (
        p.control || p.fire || p.yaw || p.pitch || p.yaw_vel || p.pitch_vel || p.yaw_acc ||
        p.pitch_acc)
        unexpected_command = true;
      ++sends;
    };
    int sends_before_destruction;
    {
      Loop loop(
        argv[1],
        [&] {
          return Loop::Context{enabled.load(), 22};
        },
        send);
      wait_status(loop, "idle");
      enabled = true;
      wait_status(loop, "no_input");

      const auto now = Loop::Clock::now();
      loop.push({}, now, {});
      wait_status(loop, "no_target");
      wait_status(loop, "expired_input");

      // A future timestamp is invalid, even though a naive age < timeout check passes it.
      loop.push({}, Loop::Clock::now(), {});
      wait_status(loop, "no_target");
      loop.push({}, Loop::Clock::now() + 10s, {});
      wait_status(loop, "expired_input");
      enabled = false;
      wait_status(loop, "idle");
      enabled = true;
      wait_status(loop, "no_input");

      sends_before_destruction = sends;
    }
    require(sends > sends_before_destruction, "Destructor did not submit a final stop");
    const int after_join = sends;
    std::this_thread::sleep_for(20ms);
    require(sends == after_join, "Command thread still sends after destruction");
    require(!unexpected_command, "No-target lifecycle emitted an active/nonzero command");

    // An exception in the worker must be visible and must still submit stop.
    sends = 0;
    {
      Loop loop(
        argv[1], []() -> Loop::Context { throw std::runtime_error("test context failure"); }, send);
      wait_status(loop, "stopped");
      require(sends == 1, "Worker failure did not submit stop");
    }
    std::cout << "Sentry command lifecycle checks passed (no target data or hardware).\n";
    return 0;
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
