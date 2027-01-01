#ifndef IO__IPC__IPC_LAYOUT_HPP
#define IO__IPC__IPC_LAYOUT_HPP

// auto-aim 与 rm27_heavy 共用的共享内存协议布局。
// rm27_heavy 侧必须使用同一份头文件（直接拷贝或共享子模块），并保持字段顺序、
// 类型、大小与 kVersion 一致。修改协议时必须同时升级 kVersion 并同步两侧。

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace io::ipc
{
inline constexpr char kDefaultShmName[] = "/rm27_heavy_ipc";
inline constexpr uint32_t kMagic = 0x524D3237U;  // "RM27"
inline constexpr uint32_t kVersion = 1U;
inline constexpr uint32_t kNoSlot = 0xFFFFFFFFU;
inline constexpr uint32_t kSlotCount = 2U;
inline constexpr int kMaxReadAttempts = 64;

// 视觉 -> rm27_heavy：云台控制命令
enum class CommandMode : uint8_t
{
  kRelease = 0U,      // 释放控制，rm27_heavy 必须忽略 yaw/pitch
  kControl = 1U,      // 控制云台，不开火
  kControlFire = 2U,  // 控制云台并开火
};

// rm27_heavy -> 视觉：操作手选择的云台模式
enum class GimbalMode : uint8_t
{
  kIdle = 0U,
  kAutoAim = 1U,
  kSmallBuff = 2U,
  kBigBuff = 3U,
};

inline constexpr uint8_t kFlagImuValid = 1U << 0;
inline constexpr uint8_t kFlagGyroValid = 1U << 1;
inline constexpr uint8_t kFlagGimbalControlled = 1U << 2;

// 视觉 -> rm27_heavy 的控制命令。字段与现有 VisionToGimbal 串口协议对齐，
// yaw/pitch 为惯性系（gimbal_imu 的 ZYX 欧拉角）绝对目标角，单位 rad。
struct VisionCommand
{
  uint64_t stamp_ns{0};  // CLOCK_MONOTONIC (steady_clock) 纳秒，命令生成时间
  uint32_t sequence{0};  // 视觉命令递增序号，0 表示尚未发送
  CommandMode mode{CommandMode::kRelease};
  uint8_t reserved0[3]{};
  float yaw{0.F};
  float yaw_vel{0.F};
  float yaw_acc{0.F};
  float pitch{0.F};
  float pitch_vel{0.F};
  float pitch_acc{0.F};
  float horizon_distance{0.F};  // 预留（无人机）
  float reserved1{0.F};
  uint32_t reserved2[4]{};
};
static_assert(sizeof(VisionCommand) == 64U, "VisionCommand layout changed");

// rm27_heavy -> 视觉的反馈。字段与既有 GimbalToVision 对齐，并补充 gyro 与校验标志。
struct HeavyFeedback
{
  uint64_t stamp_ns{0};  // CLOCK_MONOTONIC (steady_clock) 纳秒，采样时间
  uint32_t sequence{0};  // rm27_heavy 反馈递增序号
  uint8_t flags{0};      // kFlagImuValid / kFlagGyroValid / kFlagGimbalControlled
  GimbalMode mode{GimbalMode::kIdle};
  uint8_t detect_color{0};   // 0: 红方, 1: 蓝方
  uint8_t reset_tracker{0};  // 1: 请求视觉重置 tracker
  float quaternion[4]{};     // w, x, y, z，云台 gimbal_imu 姿态
  float gyro[3]{};           // rad/s，IMU 机体角速度
  float yaw{0.F};            // rad，云台 yaw 关节角
  float yaw_vel{0.F};        // rad/s，云台 yaw 关节角速度
  float pitch{0.F};          // rad，云台 pitch 关节角
  float pitch_vel{0.F};      // rad/s，云台 pitch 关节角速度
  float bullet_speed{0.F};   // m/s
  uint16_t bullet_count{0};  // 累计发射数，具体口径见 RM27_HEAVY_TODO.md
  uint16_t reserved0{0};
  uint32_t reserved1[7]{};  // 预留扩展；使用时必须升级 kVersion
};
static_assert(sizeof(HeavyFeedback) == 96U, "HeavyFeedback layout changed");

// 单写者、单读者快照通道：双缓冲 + 每个 slot 的 seqlock，读端无锁。
// 约束：每个通道只能有一个写进程/线程；读者可多线程读取。
template <typename T>
struct alignas(64) SnapshotChannel
{
  static_assert(std::is_trivially_copyable_v<T>, "snapshot payload must be trivially copyable");
  static_assert(std::atomic<uint32_t>::is_always_lock_free, "uint32 atomic must be lock-free");

  struct Slot
  {
    std::atomic<uint32_t> seq{0};  // 偶数稳定，奇数写入中
    uint32_t reserved{0};
    T data{};
  };

  bool read(T & value) const
  {
    for (int attempt = 0; attempt < kMaxReadAttempts; ++attempt) {
      const uint32_t index = active_.load(std::memory_order_acquire);
      if (index >= kSlotCount) return false;

      const Slot & slot = slots_[index];
      const uint32_t seq1 = slot.seq.load(std::memory_order_acquire);
      if (seq1 & 1U) continue;

      T copy{};
      std::memcpy(&copy, &slot.data, sizeof(T));
      std::atomic_thread_fence(std::memory_order_acquire);

      const uint32_t seq2 = slot.seq.load(std::memory_order_relaxed);
      if (seq1 == seq2) {
        value = copy;
        return true;
      }
    }
    return false;
  }

  void publish(const T & value)
  {
    const uint32_t previous = active_.load(std::memory_order_relaxed);
    const uint32_t index = previous < kSlotCount ? (previous ^ 1U) : 0U;
    Slot & slot = slots_[index];

    const uint32_t seq = slot.seq.load(std::memory_order_relaxed);
    slot.seq.store(seq + 1U, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    std::memcpy(&slot.data, &value, sizeof(T));
    slot.seq.store(seq + 2U, std::memory_order_release);
    active_.store(index, std::memory_order_release);
  }

  std::atomic<uint32_t> active_{kNoSlot};
  Slot slots_[kSlotCount];
};

struct alignas(64) SharedBlockHeader
{
  uint32_t magic{kMagic};
  uint32_t version{kVersion};
  uint32_t size{0};
  uint32_t reserved{0};
  uint8_t padding[48]{};
};
static_assert(sizeof(SharedBlockHeader) == 64U, "SharedBlockHeader layout changed");

struct alignas(64) SharedBlock
{
  SharedBlockHeader header{};
  SnapshotChannel<VisionCommand> vision_command{};
  SnapshotChannel<HeavyFeedback> heavy_feedback{};
};
static_assert(alignof(SharedBlock) == 64U, "SharedBlock must be cache line aligned");

inline uint64_t monotonic_now_ns()
{
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()
                                                           .time_since_epoch())
      .count());
}

inline std::chrono::steady_clock::time_point to_steady_time(uint64_t stamp_ns)
{
  return std::chrono::steady_clock::time_point(
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::nanoseconds(stamp_ns)));
}

}  // namespace io::ipc

#endif  // IO__IPC__IPC_LAYOUT_HPP
