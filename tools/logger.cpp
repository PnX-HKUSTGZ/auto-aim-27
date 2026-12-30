#include "logger.hpp"

#include <fmt/chrono.h>
#include <spdlog/async.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <chrono>
#include <filesystem>
#include <mutex>
#include <string>
#include <utility>

namespace tools
{
std::shared_ptr<spdlog::logger> logger_ = nullptr;
std::shared_ptr<spdlog::logger> file_logger_ = nullptr;
std::shared_ptr<spdlog::logger> console_logger_ = nullptr;
std::once_flag logger_once_;
#ifndef _WIN32
std::shared_ptr<spdlog::sinks::stdout_color_sink_mt> console_sink_ = nullptr;
#endif

void set_logger()
{
  std::filesystem::create_directories("logs");
  auto file_name = fmt::format("logs/{:%Y-%m-%d_%H-%M-%S}.log", std::chrono::system_clock::now());
  auto file_sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(file_name, true);
  file_sink->set_level(spdlog::level::debug);

  auto console_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
  console_sink->set_level(spdlog::level::debug);
#ifndef _WIN32
  console_sink_ = console_sink;
#endif

  auto combined_logger =
    std::make_shared<spdlog::logger>("", spdlog::sinks_init_list{file_sink, console_sink});
  combined_logger->set_level(spdlog::level::debug);
  combined_logger->flush_on(spdlog::level::info);

  file_logger_ = std::make_shared<spdlog::logger>("", file_sink);
  console_logger_ = std::make_shared<spdlog::logger>("", console_sink);
  for (const auto & split_logger : {file_logger_, console_logger_}) {
    split_logger->set_level(spdlog::level::debug);
    split_logger->flush_on(spdlog::level::info);
  }
  logger_ = std::move(combined_logger);
}

void ensure_logger()
{
  std::call_once(logger_once_, set_logger);
}

std::shared_ptr<spdlog::logger> logger()
{
  ensure_logger();
  return logger_;
}

void log_with_console_color(
  spdlog::level::level_enum level, const std::string & plain_message,
  const std::string & colored_message)
{
  ensure_logger();
  file_logger_->log(level, plain_message);
#ifndef _WIN32
  console_logger_->log(level, console_sink_->should_color() ? colored_message : plain_message);
#else
  console_logger_->log(level, plain_message);
#endif
}

}  // namespace tools
