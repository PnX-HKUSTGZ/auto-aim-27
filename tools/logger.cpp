#include "logger.hpp"

#include <fmt/chrono.h>
#include <spdlog/async.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <string>

namespace tools
{
std::shared_ptr<spdlog::logger> logger()
{
  // Keep terminal I/O off control threads, even when the log queue is full.
  static auto pool = std::make_shared<spdlog::details::thread_pool>(8192, 1);
  static auto instance = [] {
    auto file_name = fmt::format("logs/{:%Y-%m-%d_%H-%M-%S}.log", std::chrono::system_clock::now());
    auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(file_name, true);
    file_sink->set_level(spdlog::level::debug);

    auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    console_sink->set_level(spdlog::level::debug);

    auto result = std::make_shared<spdlog::async_logger>(
      "", spdlog::sinks_init_list{file_sink, console_sink}, pool,
      spdlog::async_overflow_policy::overrun_oldest);
    result->set_level(spdlog::level::debug);
    result->flush_on(spdlog::level::info);
    return result;
  }();
  return instance;
}

}  // namespace tools
