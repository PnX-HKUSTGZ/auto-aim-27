#ifndef TOOLS__LOGGER_HPP
#define TOOLS__LOGGER_HPP

#include <spdlog/spdlog.h>

#include <string>

namespace tools
{
std::shared_ptr<spdlog::logger> logger();

// 向文件写入纯文本，向支持 ANSI 颜色的终端写入带颜色的文本。
// 两份文本应只在终端样式上有区别。
void log_with_console_color(
  spdlog::level::level_enum level, const std::string & plain_message,
  const std::string & colored_message);

}  // namespace tools

#endif  // TOOLS__LOGGER_HPP
