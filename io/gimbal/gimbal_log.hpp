#ifndef IO__GIMBAL_LOG_HPP
#define IO__GIMBAL_LOG_HPP

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "tools/thread_safe_queue.hpp"

namespace io
{
constexpr uint8_t kGimbalLogMagic = 0x5D;
constexpr std::size_t kGimbalLogPacketSize = 59;
constexpr std::size_t kGimbalLogSlotCount = 28;

// 负责下位机日志帧的配置、解码和异步输出。串口本身仍由 Gimbal 独占，
// GimbalLog 只接收已经读完整的 59 字节帧。
class GimbalLog
{
public:
  enum class ResultFilter
  {
    All,
    Success,
    Failure
  };

  explicit GimbalLog(const YAML::Node & config);
  ~GimbalLog();

  bool enabled() const { return enabled_; }

  // enable=false 时不解析，调用方仍应先读取完整帧再调用本函数。
  void submit(const std::array<uint8_t, kGimbalLogPacketSize> & packet);

private:
  using Packet = std::array<uint8_t, kGimbalLogPacketSize>;

  bool enabled_ = false;
  int min_severity_ = 0;
  std::vector<uint8_t> modules_;
  std::vector<uint8_t> submodules_;
  ResultFilter result_filter_ = ResultFilter::All;
  bool raw_packet_ = false;
  std::atomic<bool> quit_ = false;
  tools::ThreadSafeQueue<Packet> queue_{128};
  std::thread output_thread_;

  void decode_and_output(const Packet & packet);
  void output_loop();
};
}  // namespace io

#endif  // IO__GIMBAL_LOG_HPP
