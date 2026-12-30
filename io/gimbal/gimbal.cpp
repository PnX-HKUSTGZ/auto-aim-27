#include "gimbal.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>

#include "tools/crc.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
template <typename T>
T read_or(const YAML::Node & yaml, const std::string & key, const T & default_value)
{
  return yaml[key] ? yaml[key].as<T>() : default_value;
}

std::chrono::steady_clock::duration frequency_to_period(double hz, double fallback_hz)
{
  if (!std::isfinite(hz) || hz <= 0.0) hz = fallback_hz;
  return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / hz));
}

template <typename Packet>
bool write_serial_packet(serial::Serial & serial, Packet packet)
{
  packet.crc16 = tools::get_crc16(
    reinterpret_cast<const uint8_t *>(&packet), sizeof(packet) - sizeof(packet.crc16));
  return serial.write(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet)) == sizeof(packet);
}

}  // namespace
Gimbal::Gimbal(const std::string & config_path)
: gimbal_log_(tools::load(config_path)["gimbal_log"])
{
  auto yaml = tools::load(config_path);
  auto com_port = tools::read<std::string>(yaml, "com_port");

  const auto baud_rate = read_or<uint32_t>(yaml, "baud_rate", 115200);
  vision_min_period_ =
    frequency_to_period(read_or<double>(yaml, "vision_tx_max_hz", 100.0), 100.0);
  nav_min_period_ = frequency_to_period(read_or<double>(yaml, "nav_tx_max_hz", 50.0), 50.0);
  vision_timeout_ =
    std::chrono::milliseconds(std::max(0, read_or<int>(yaml, "vision_timeout_ms", 100)));
  nav_timeout_ =
    std::chrono::milliseconds(std::max(0, read_or<int>(yaml, "nav_timeout_ms", 200)));
  decision_queue_capacity_ =
    static_cast<std::size_t>(std::max(1, read_or<int>(yaml, "decision_queue_capacity", 16)));

  // Optional receive-rate diagnostics.  The default is deliberately disabled so
  // existing deployments do not get an extra once-per-second log line.
  const auto frequency_yaml = yaml["gimbal_rx_frequency"];
  if (frequency_yaml) {
    if (frequency_yaml.IsScalar()) {
      rx_frequency_log_enabled_ = frequency_yaml.as<bool>();
    } else if (frequency_yaml.IsMap()) {
      rx_frequency_log_enabled_ = read_or<bool>(frequency_yaml, "enabled", false);
      const auto packet = read_or<std::string>(frequency_yaml, "packet", "gimbal");
      if (packet == "gimbal" || packet == "gimbal_to_vision" || packet == "0x5a") {
        rx_frequency_packet_ = RxFrequencyPacket::GimbalToVision;
      } else if (
        packet == "log" || packet == "gimbal_log" || packet == "0x5d") {
        rx_frequency_packet_ = RxFrequencyPacket::GimbalLog;
      } else if (
        packet == "referee" || packet == "referee_uplink" || packet == "0xaa:0x01") {
        rx_frequency_packet_ = RxFrequencyPacket::RefereeUplink;
      } else if (packet == "unified" || packet == "0xaa") {
        rx_frequency_packet_ = RxFrequencyPacket::Unified;
      } else if (packet == "all") {
        rx_frequency_packet_ = RxFrequencyPacket::All;
      } else {
        tools::logger()->warn(
          "[Gimbal] Unknown gimbal_rx_frequency.packet '{}', using 'gimbal'.", packet);
      }
      const auto interval_ms = std::max(1, read_or<int>(frequency_yaml, "interval_ms", 1000));
      rx_frequency_log_period_ = std::chrono::milliseconds(interval_ms);
    }
  }

  cmd_vel_linear_scale_ =
    std::max(0.0, read_or<double>(yaml, "cmd_vel_linear_scale", 1.0));
  follow_mark_default_value_ = static_cast<uint8_t>(std::clamp(
    read_or<int>(yaml, "follow_mark_default_value", 2), 0,
    static_cast<int>(std::numeric_limits<uint8_t>::max())));
  follow_mark_start_value_ = static_cast<uint8_t>(std::clamp(
    read_or<int>(yaml, "follow_mark_start_value", 1), 0,
    static_cast<int>(std::numeric_limits<uint8_t>::max())));
  follow_mark_rough_value_ = static_cast<uint8_t>(std::clamp(
    read_or<int>(yaml, "follow_mark_rough_value", 0), 0,
    static_cast<int>(std::numeric_limits<uint8_t>::max())));
  follow_mark_hold_nav_count_ =
    std::max(0, read_or<int>(yaml, "follow_mark_hold_nav_count", 10));
  follow_mark_zero_linear_scale_ =
    std::max(0.0, read_or<double>(yaml, "follow_mark_zero_linear_scale", 0.5));
  follow_mark_ = follow_mark_default_value_;

  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(baud_rate);
    serial_.open();
    serial::Timeout timeout(10, 50, 0, 50, 0);
    serial_.setTimeout(timeout);
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  read_thread_ = std::thread(&Gimbal::read_thread, this);
  tx_thread_ = std::thread(&Gimbal::tx_loop, this);

  // 等第一帧；用带超时的 pop 轮询退出标志，避免 Ctrl+C 被 condition_variable 吞掉。
  std::tuple<Eigen::Quaterniond, Clock::time_point> first;
  while (!tools::exit_requested()) {
    if (queue_.pop_for(first, std::chrono::milliseconds(100))) {
      quaternion_interpolator_.reset(first);
      tools::logger()->info("[Gimbal] First q received.");
      return;
    }
  }

  tools::logger()->info("[Gimbal] Exit requested before first frame.");
}

Gimbal::~Gimbal()
{
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    quit_ = true;
  }
  tx_cv_.notify_all();
  if (tx_thread_.joinable()) tx_thread_.join();
  if (read_thread_.joinable()) read_thread_.join();

  // 尽力在关闭串口前让 MCU 停止，避免它保持最后一拍控制量直到自己的 watchdog 超时。
  if (serial_.isOpen()) {
    try {
      VisionToGimbal stop{};
      stop.mode = 0;
      write_serial_packet(serial_, stop);

      NavToGimbalV2 nav_stop{};
      write_serial_packet(serial_, nav_stop);
    } catch (...) {
      // 退出路径上不再重连或抛出。
    }
  }

  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

RefereeState Gimbal::referee_state() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return referee_state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

Eigen::Quaterniond Gimbal::q(
  std::chrono::steady_clock::time_point t, QuaternionInterpolationDiagnostics * diagnostics)
{
  std::lock_guard<std::mutex> lock(attitude_mutex_);
  if (diagnostics) *diagnostics = {};
  while (!tools::exit_requested() && !quit_) {
    if (attitude_reset_requested_.exchange(false)) quaternion_interpolator_.reset();

    const auto next = [this]() -> std::optional<QuaternionInterpolator::Sample> {
      while (!tools::exit_requested() && !quit_ && !attitude_reset_requested_) {
        QuaternionInterpolator::Sample sample;
        if (!queue_.pop_for(sample, std::chrono::milliseconds(100))) continue;
        if (attitude_reset_requested_ || tools::exit_requested() || quit_) return std::nullopt;
        return sample;
      }
      return std::nullopt;
    };
    const auto result = quaternion_interpolator_.at(t, next, diagnostics);
    // Reconnect may invalidate endpoints while at() waits for the next sample.
    if (attitude_reset_requested_) continue;
    if (tools::exit_requested() || quit_) break;
    if (result) {
      last_q_ = *result;
      return last_q_;
    }
  }

  // 仅退出路径返回最后一帧姿态；调用方应立即检查 exiter.exit() 并跳出循环。
  if (diagnostics) *diagnostics = {};
  return last_q_;
}

bool Gimbal::latest_orientation(GimbalOrientationSample & sample) const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (latest_orientation_.sequence == 0) return false;
  sample = latest_orientation_;
  return true;
}

void Gimbal::send(const VisionToGimbal & command)
{
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    latest_vision_ = command;
    latest_vision_.header = 0xA5;
    vision_pending_ = true;
    has_vision_ = true;
    vision_watchdog_sent_ = false;
    vision_updated_at_ = Clock::now();
  }
  tx_cv_.notify_one();
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  VisionToGimbal command{};
  command.mode = control ? (fire ? 2 : 1) : 0;
  command.yaw = yaw;
  command.yaw_vel = yaw_vel;
  command.yaw_acc = yaw_acc;
  command.pitch = pitch;
  command.pitch_vel = pitch_vel;
  command.pitch_acc = pitch_acc;
  send(command);
}

void Gimbal::send_navigation(
  float linear_x, float linear_y, float linear_z, float angular_x, float angular_y,
  float angular_z)
{
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    // /cmd_vel already carries a chassis-frame ROS twist. Axis/sign conversion
    // belongs in the navigation frame transform, not in the serial transport.
    latest_nav_.linear_x = -2*linear_x;
    latest_nav_.linear_y = -2*linear_y;
    latest_nav_.linear_z = linear_z;
    latest_nav_.angular_x = angular_x;
    latest_nav_.angular_y = angular_y;
    latest_nav_.angular_z = angular_z;
    nav_pending_ = true;
    has_nav_ = true;
    nav_watchdog_sent_ = false;
    nav_updated_at_ = Clock::now();
  }
  tx_cv_.notify_one();
}

uint8_t Gimbal::set_follow_mark(bool enabled)
{
  std::lock_guard<std::mutex> lock(tx_mutex_);
  follow_mark_hold_remaining_ = 0;
  follow_mark_ = follow_mark_default_value_;
  if (enabled) {
    if (follow_mark_hold_nav_count_ > 0) {
      follow_mark_ = follow_mark_start_value_;
      follow_mark_hold_remaining_ = follow_mark_hold_nav_count_;
    } else {
      follow_mark_ = follow_mark_rough_value_;
    }
  }
  return follow_mark_;
}

bool Gimbal::send_decision_command(const DecisionCommand & command)
{
  {
    std::lock_guard<std::mutex> lock(tx_mutex_);
    if (quit_ || decision_cmd_queue_.size() >= decision_queue_capacity_) return false;
    decision_cmd_queue_.push_back(command);
  }
  tx_cv_.notify_one();
  return true;
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

bool Gimbal::read_gimbal_log_packet()
{
  std::array<uint8_t, kGimbalLogPacketSize> packet{};
  packet[0] = kGimbalLogMagic;

  if (!read(packet.data() + 1, packet.size() - 1)) return false;

  record_rx_packet(RxFrequencyPacket::GimbalLog, Clock::now());
  // GimbalLog::submit() intentionally does nothing when enable=false, but the
  // complete frame has already been consumed so the main protocol stays synced.
  gimbal_log_.submit(packet);
  return true;
}

void Gimbal::record_rx_packet(RxFrequencyPacket packet, Clock::time_point timestamp)
{
  if (!rx_frequency_log_enabled_) return;

  if (rx_frequency_window_start_ == Clock::time_point{}) {
    rx_frequency_window_start_ = timestamp;
  }

  bool selected = false;
  switch (rx_frequency_packet_) {
    case RxFrequencyPacket::GimbalToVision:
      selected = packet == RxFrequencyPacket::GimbalToVision;
      break;
    case RxFrequencyPacket::GimbalLog:
      selected = packet == RxFrequencyPacket::GimbalLog;
      break;
    case RxFrequencyPacket::RefereeUplink:
      selected = packet == RxFrequencyPacket::RefereeUplink;
      break;
    case RxFrequencyPacket::Unified:
      selected =
        packet == RxFrequencyPacket::Unified || packet == RxFrequencyPacket::RefereeUplink;
      break;
    case RxFrequencyPacket::All:
      selected = true;
      break;
  }

  if (selected) ++rx_frequency_packet_count_;
  maybe_log_rx_frequency(timestamp);
}

void Gimbal::maybe_log_rx_frequency(Clock::time_point timestamp)
{
  if (!rx_frequency_log_enabled_) return;
  if (rx_frequency_window_start_ == Clock::time_point{}) {
    rx_frequency_window_start_ = timestamp;
    return;
  }

  const auto elapsed = timestamp - rx_frequency_window_start_;
  if (elapsed < rx_frequency_log_period_) return;

  const double elapsed_seconds = std::chrono::duration<double>(elapsed).count();
  const double frequency =
    elapsed_seconds > 0.0 ? static_cast<double>(rx_frequency_packet_count_) / elapsed_seconds : 0.0;

  const char * packet_name = "all";
  switch (rx_frequency_packet_) {
    case RxFrequencyPacket::GimbalToVision:
      packet_name = "0x5A GimbalToVision";
      break;
    case RxFrequencyPacket::GimbalLog:
      packet_name = "0x5D GimbalLog";
      break;
    case RxFrequencyPacket::RefereeUplink:
      packet_name = "0xAA type=0x01 RefereeUplink";
      break;
    case RxFrequencyPacket::Unified:
      packet_name = "0xAA unified";
      break;
    case RxFrequencyPacket::All:
      break;
  }

  tools::logger()->info(
    "[Gimbal] RX {} frequency: {:.2f} Hz ({} valid packets/{:.2f} s)", packet_name, frequency,
    rx_frequency_packet_count_, elapsed_seconds);
  rx_frequency_packet_count_ = 0;
  rx_frequency_window_start_ = timestamp;
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  int error_count = 0;

  while (!quit_) {
    maybe_log_rx_frequency(Clock::now());

    if (reconnect_requested_.exchange(false)) {
      reconnect();
      continue;
    }

    if (error_count > 5000) {
      error_count = 0;
      tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
      reconnect();
      continue;
    }

    uint8_t header = 0;
    if (!read(&header, 1)) {
      error_count++;
      tools::logger()->debug("[Gimbal] read header failed, error_count={}", error_count);
      continue;
    }

    // 下位机日志帧：固定 59 字节、无 CRC。无论 enable 是否开启，都必须消费完整帧；
    // enable=false 时 read_gimbal_log_packet() 只读入临时缓冲后返回。
    if (header == kGimbalLogMagic) {
      if (read_gimbal_log_packet())
        error_count = 0;
      else {
        ++error_count;
        tools::logger()->debug("[Gimbal] gimbal log packet read failed.");
      }
      continue;
    }

    // 统一帧（协议 v1）：0xAA 开头、变长。只有完整合法的帧才清零错误计数，
    // 否则线上杂散的 0xAA 会让重连阈值永远达不到。
    if (header == kFrameMagic) {
      if (read_unified_frame()) error_count = 0;
      continue;
    }

    if (header != 0x5A) continue;

    rx_data_.header = header;
    auto t = std::chrono::steady_clock::now();

    if (!read(
          reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.header),
          sizeof(rx_data_) - sizeof(rx_data_.header))) {
      error_count++;
      tools::logger()->debug("[Gimbal] read payload failed, error_count={}", error_count);
      continue;
    }

    if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_))) {
      tools::logger()->debug("[Gimbal] CRC16 check failed.");
      continue;
    }

    error_count = 0;
    record_rx_packet(RxFrequencyPacket::GimbalToVision, Clock::now());
    Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
    //Eigen::Quaterniond q(1, 0, 0, 0);
    queue_.push({q, t});

    std::lock_guard<std::mutex> lock(state_mutex_);

    state_.yaw = rx_data_.yaw;
    state_.yaw_vel = rx_data_.yaw_vel;
    state_.pitch = rx_data_.pitch;
    state_.pitch_vel = rx_data_.pitch_vel;
    state_.bullet_speed = rx_data_.bullet_speed;
    state_.bullet_count = rx_data_.bullet_count;
    latest_orientation_.q = q;
    latest_orientation_.timestamp = t;
    latest_orientation_.yaw = rx_data_.yaw;
    latest_orientation_.pitch = rx_data_.pitch;
    ++latest_orientation_.sequence;

    referee_state_.sequence++;
    referee_state_.detect_color = rx_data_.detect_color;
    referee_state_.reset_tracker = rx_data_.reset_tracker;
    referee_state_.game_start = rx_data_.game_start;
    referee_state_.game_status = rx_data_.game_start ? 4 : 0;
    referee_state_.can_rebuild_outpost = rx_data_.can_rebuild_outpost;
    referee_state_.sentry_hp = rx_data_.sentryHP;
    referee_state_.our_base_hp = rx_data_.our_baseHP;
    referee_state_.enemy_base_hp = rx_data_.enemy_baseHP;
    referee_state_.our_outpost_hp = rx_data_.our_outpostHP;
    referee_state_.enemy_outpost_hp = rx_data_.enemy_outpostHP;
    referee_state_.remain_ammo = rx_data_.remain_ammo;

    switch (uint8_t(rx_data_.mode)) {
      case 0:
        mode_ = GimbalMode::IDLE;
        break;
      case 1:
        mode_ = GimbalMode::AUTO_AIM;
        break;
      case 2:
        mode_ = GimbalMode::SMALL_BUFF;
        break;
      case 3:
        mode_ = GimbalMode::BIG_BUFF;
        break;
      default:
        mode_ = GimbalMode::IDLE;
        tools::logger()->warn("[Gimbal] Invalid mode: {}", uint8_t(rx_data_.mode));
        break;
    }
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

bool Gimbal::read_unified_frame()
{
  uint8_t head[4];
  if (!read(head, sizeof(head))) {
    tools::logger()->debug("[Gimbal] unified header read failed.");
    return false;
  }

  const uint8_t version = head[0];
  const uint8_t type = head[1];
  const uint16_t length = static_cast<uint16_t>(head[2]) | (static_cast<uint16_t>(head[3]) << 8);
  if (version != kFrameVersion || length > kFrameMaxPayload) {
    tools::logger()->debug("[Gimbal] unified frame version/length invalid.");
    return false;
  }

  uint8_t payload[kFrameMaxPayload]{};
  if (length > 0 && !read(payload, length)) {
    tools::logger()->debug("[Gimbal] unified payload read failed.");
    return false;
  }

  uint8_t crc_bytes[2];
  if (!read(crc_bytes, sizeof(crc_bytes))) {
    tools::logger()->debug("[Gimbal] unified crc read failed.");
    return false;
  }

  uint8_t buffer[4 + kFrameMaxPayload + 2];
  buffer[0] = head[0];
  buffer[1] = head[1];
  buffer[2] = head[2];
  buffer[3] = head[3];
  if (length > 0) std::memcpy(buffer + 4, payload, length);
  buffer[4 + length] = crc_bytes[0];
  buffer[5 + length] = crc_bytes[1];

  // CRC 覆盖 version..payload（偏移 1 ~ 4+length），check_crc16 的 len 含末尾 crc。
  if (!tools::check_crc16(buffer, static_cast<uint32_t>(6 + length))) {
    tools::logger()->debug("[Gimbal] unified frame CRC16 check failed.");
    return false;
  }

  const auto packet =
    type == kFrameTypeRefereeUplink && length == sizeof(RefereeUplinkPayload)
      ? RxFrequencyPacket::RefereeUplink
      : RxFrequencyPacket::Unified;
  record_rx_packet(packet, Clock::now());
  handle_unified_frame(type, payload, length);
  return true;
}

void Gimbal::handle_unified_frame(uint8_t type, const uint8_t * payload, uint16_t length)
{
  if (type == kFrameTypeRefereeUplink && length == sizeof(RefereeUplinkPayload)) {
    RefereeUplinkPayload packet;
    std::memcpy(&packet, payload, sizeof(packet));

    std::lock_guard<std::mutex> lock(state_mutex_);
    referee_state_.sequence++;
    referee_state_.has_unified = true;
    referee_state_.game_status = packet.game_status;
    referee_state_.game_start = packet.game_status == 4;
    referee_state_.game_time_remaining = packet.game_time_remaining;
    referee_state_.coins = packet.coin_remaining;
    referee_state_.detect_color = packet.detect_color;
    referee_state_.can_rebuild_outpost = (packet.flags & 0x01) != 0;
    referee_state_.sentry_hp = packet.sentry_hp;
    referee_state_.remain_ammo = packet.sentry_ammo;
    referee_state_.our_base_hp = packet.our_base_hp;
    referee_state_.our_outpost_hp = packet.our_outpost_hp;
    referee_state_.enemy_base_hp = packet.enemy_base_hp;
    referee_state_.enemy_outpost_hp = packet.enemy_outpost_hp;
    referee_state_.event_code = packet.event_code;
    referee_state_.sentry_info_1 = packet.sentry_info_1;
    referee_state_.sentry_info_2 = packet.sentry_info_2;
  }
}

void Gimbal::tx_loop()
{
  tools::logger()->info("[Gimbal] tx_thread started.");

  while (!quit_) {
    std::optional<VisionToGimbal> vision_packet;
    std::optional<NavToGimbalV2> nav_packet;
    std::optional<DecisionCommand> decision_packet;

    {
      std::unique_lock<std::mutex> lock(tx_mutex_);
      while (!quit_) {
        const auto now = Clock::now();
        const bool decision_due = !decision_cmd_queue_.empty();
        const bool vision_due = vision_pending_ && now >= vision_next_send_at_;
        const bool nav_due = nav_pending_ && now >= nav_next_send_at_;
        const bool vision_watchdog_due =
          has_vision_ && !vision_watchdog_sent_ && vision_timeout_ > Clock::duration::zero() &&
          now >= vision_updated_at_ + vision_timeout_;
        const bool nav_watchdog_due =
          has_nav_ && !nav_watchdog_sent_ && nav_timeout_ > Clock::duration::zero() &&
          now >= nav_updated_at_ + nav_timeout_;

        if (decision_due || vision_due || nav_due || vision_watchdog_due || nav_watchdog_due) {
          if (decision_due) {
            decision_packet = decision_cmd_queue_.front();
            decision_cmd_queue_.pop_front();
          }

          if (vision_due) {
            vision_packet = latest_vision_;
            vision_pending_ = false;
            vision_next_send_at_ = now + vision_min_period_;
          } else if (vision_watchdog_due) {
            VisionToGimbal stop{};
            stop.mode = 0;
            vision_packet = stop;
            vision_watchdog_sent_ = true;
            vision_next_send_at_ = now + vision_min_period_;
          }

          if (nav_due) {
            nav_packet = latest_nav_;
            nav_packet->follow_mark = follow_mark_;
            const double follow_scale =
              follow_mark_ == 0 ? follow_mark_zero_linear_scale_ : 1.0;
            nav_packet->linear_x = static_cast<float>(
              nav_packet->linear_x * cmd_vel_linear_scale_ * follow_scale);
            nav_packet->linear_y = static_cast<float>(
              nav_packet->linear_y * cmd_vel_linear_scale_ * follow_scale);
            nav_pending_ = false;
            nav_next_send_at_ = now + nav_min_period_;

            if (follow_mark_hold_remaining_ > 0) {
              --follow_mark_hold_remaining_;
              if (follow_mark_hold_remaining_ == 0) follow_mark_ = follow_mark_rough_value_;
            }
          } else if (nav_watchdog_due) {
            NavToGimbalV2 stop{};
            stop.follow_mark = follow_mark_;
            nav_packet = stop;
            nav_watchdog_sent_ = true;
            nav_next_send_at_ = now + nav_min_period_;
          }
          break;
        }

        auto wake_at = Clock::time_point::max();
        if (vision_pending_) wake_at = std::min(wake_at, vision_next_send_at_);
        if (nav_pending_) wake_at = std::min(wake_at, nav_next_send_at_);
        if (has_vision_ && !vision_watchdog_sent_ && vision_timeout_ > Clock::duration::zero()) {
          wake_at = std::min(wake_at, vision_updated_at_ + vision_timeout_);
        }
        if (has_nav_ && !nav_watchdog_sent_ && nav_timeout_ > Clock::duration::zero()) {
          wake_at = std::min(wake_at, nav_updated_at_ + nav_timeout_);
        }

        if (wake_at == Clock::time_point::max())
          tx_cv_.wait(lock);
        else
          tx_cv_.wait_until(lock, wake_at);
      }
    }

    if (quit_) break;

    {
      std::lock_guard<std::mutex> serial_lock(serial_mutex_);
      if (vision_packet) write_packet(*vision_packet);
      if (nav_packet) write_packet(*nav_packet);
      if (decision_packet) {
        write_unified_frame(
          kFrameTypeDecisionCommand, reinterpret_cast<const uint8_t *>(&*decision_packet),
          sizeof(DecisionCommand));
      }
    }
  }

  std::lock_guard<std::mutex> lock(tx_mutex_);
  decision_cmd_queue_.clear();
  tools::logger()->info("[Gimbal] tx_thread stopped.");
}

bool Gimbal::write_packet(VisionToGimbal packet)
{
  try {
    if (write_serial_packet(serial_, packet)) return true;
    tools::logger()->warn("[Gimbal] Incomplete VisionToGimbal write.");
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write VisionToGimbal: {}", e.what());
  }
  reconnect_requested_ = true;
  return false;
}

bool Gimbal::write_packet(NavToGimbalV2 packet)
{
  try {
    if (write_serial_packet(serial_, packet)) return true;
    tools::logger()->warn("[Gimbal] Incomplete NavToGimbalV2 write.");
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write NavToGimbalV2: {}", e.what());
  }
  reconnect_requested_ = true;
  return false;
}

bool Gimbal::write_unified_frame(uint8_t type, const uint8_t * payload, uint16_t length)
{
  if (length > kFrameMaxPayload) return false;

  // 先组 version..payload 段并追加 crc，再在前面补 magic，保证 CRC 覆盖范围正确。
  uint8_t body[4 + kFrameMaxPayload + 2];
  body[0] = kFrameVersion;
  body[1] = type;
  body[2] = static_cast<uint8_t>(length & 0xFF);
  body[3] = static_cast<uint8_t>((length >> 8) & 0xFF);
  if (length > 0) std::memcpy(body + 4, payload, length);
  const uint16_t crc = tools::get_crc16(body, static_cast<uint32_t>(4 + length));
  body[4 + length] = static_cast<uint8_t>(crc & 0xFF);
  body[5 + length] = static_cast<uint8_t>((crc >> 8) & 0xFF);

  uint8_t frame[1 + 4 + kFrameMaxPayload + 2];
  frame[0] = kFrameMagic;
  std::memcpy(frame + 1, body, static_cast<size_t>(6 + length));

  try {
    const size_t total = static_cast<size_t>(7 + length);
    if (serial_.write(frame, total) == total) return true;
    tools::logger()->warn("[Gimbal] Incomplete unified frame write.");
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write unified frame: {}", e.what());
  }
  reconnect_requested_ = true;
  return false;
}

void Gimbal::reconnect()
{
  std::lock_guard<std::mutex> serial_lock(serial_mutex_);
  queue_.clear();
  // Never acquire attitude_mutex_ here: q() can hold it while waiting for us.
  // The consumer clears its own cached endpoints before reading the new stream.
  attitude_reset_requested_ = true;
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    try {
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
      serial_.open();  // 尝试重新打开
      serial::Timeout timeout(10, 50, 0, 50, 0);
      serial_.setTimeout(timeout);
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io
