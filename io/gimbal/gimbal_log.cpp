#include "gimbal_log.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <optional>
#include <sstream>
#include <utility>

#include "tools/logger.hpp"

namespace io
{
namespace
{
struct Record
{
  std::size_t slot = 0;
  uint8_t offset = 0;
  uint8_t severity = 0;
  uint8_t module = 0;
  uint8_t code = 0;
};

using Slot = std::optional<Record>;

bool is_controller(uint8_t module)
{
  return module >= 5 && module <= 7;
}

const char * severity_text(uint8_t severity)
{
  static constexpr const char * kLevels[] = {"[DEBUG]", "[INFO]", "[WARNING]", "[ERROR]"};
  return severity < 4 ? kLevels[severity] : "[UNKNOWN]";
}

const char * severity_color(uint8_t severity)
{
  // 与 spdlog 默认 stdout_color_sink 的 debug/info/warn/error 配色一致。
  static constexpr const char * kColors[] = {
    "\033[36m", "\033[32m", "\033[33m\033[1m", "\033[31m\033[1m"};
  return severity < 4 ? kColors[severity] : "";
}

std::string colorize_severity(const std::string & value, uint8_t severity)
{
  if (severity >= 4) return value;
  const std::string label = severity_text(severity);
  const auto position = value.find(label);
  if (position == std::string::npos) return value;

  std::string result = value;
  result.replace(
    position, label.size(), fmt::format("{}{}\033[m", severity_color(severity), label));
  return result;
}

const char * module_text(uint8_t module)
{
  static constexpr const char * kModules[] = {
    "general", "imu", "remoter", "usb", "root", "chassis", "gimbal", "shooter"};
  return module < 8 ? kModules[module] : "unknown";
}

const char * group_text(uint8_t group)
{
  switch (group) {
    case 0:
      return "mode";
    case 1:
      return "motor";
    case 2:
      return "tx";
    case 3:
      return "rx";
    default:
      return nullptr;
  }
}

const char * submodule_text(uint8_t submodule)
{
  return group_text(submodule);
}

std::string binary_code(uint8_t code)
{
  return fmt::format("{:05b}", code & 0x1F);
}

std::optional<uint8_t> module_code(const std::string & name)
{
  if (name == "general" || name == "common") return 0;
  if (name == "imu") return 1;
  if (name == "remoter") return 2;
  if (name == "usb") return 3;
  if (name == "root") return 4;
  if (name == "chassis" || name == "chassis_controller") return 5;
  if (name == "gimbal" || name == "gimbal_controller") return 6;
  if (name == "shooter" || name == "shooter_controller") return 7;
  return std::nullopt;
}

std::optional<uint8_t> submodule_code(const std::string & name)
{
  if (name == "mode" || name == "none") return 0;
  if (name == "motor") return 1;
  if (name == "send" || name == "tx") return 2;
  if (name == "receive" || name == "rx") return 3;
  return std::nullopt;
}

int severity_code(const YAML::Node & node)
{
  if (node.IsScalar()) {
    try {
      const auto numeric = node.as<int>();
      if (numeric >= 0 && numeric <= 3) return numeric;
    } catch (...) {
    }
    const auto name = node.as<std::string>();
    if (name == "debug" || name == "low_info") return 0;
    if (name == "info") return 1;
    if (name == "warning" || name == "warn") return 2;
    if (name == "error") return 3;
  }
  return -1;
}

template <typename Converter>
std::vector<uint8_t> read_list(const YAML::Node & config, const char * key, Converter converter)
{
  std::vector<uint8_t> result;
  const auto node = config[key];
  if (!node) return result;
  if (!node.IsSequence()) {
    tools::logger()->error("[YAML] gimbal_log.{} must be a list.", key);
    std::exit(1);
  }
  for (const auto & item : node) {
    const auto value = converter(item.IsScalar() ? item.as<std::string>() : std::string{});
    if (!value) {
      tools::logger()->error("[YAML] invalid gimbal_log.{} entry.", key);
      std::exit(1);
    }
    result.push_back(*value);
  }
  return result;
}

bool contains(const std::vector<uint8_t> & list, uint8_t value)
{
  return list.empty() || std::find(list.begin(), list.end(), value) != list.end();
}

bool result_allowed(GimbalLog::ResultFilter filter, bool success)
{
  return filter == GimbalLog::ResultFilter::All ||
         (filter == GimbalLog::ResultFilter::Success && success) ||
         (filter == GimbalLog::ResultFilter::Failure && !success);
}

std::optional<std::string> controller_message(
  uint8_t module, uint8_t submodule, uint8_t info, bool result)
{
  const auto suffix = result ? "成功" : "失败";
  if (submodule == 0) {
    switch (info) {
      case 0:
        return fmt::format("初始化{}", suffix);
      case 1:
        return fmt::format("控制线程启动{}", suffix);
      case 2:
        return fmt::format("控制循环执行{}", suffix);
      default:
        return std::nullopt;
    }
  }
  if (submodule == 1) {
    switch (info) {
      case 0:
        return fmt::format("电机注册{}", suffix);
      case 1:
        return result ? "电机全部在线" : "电机未全部在线";
      case 2:
        return result ? "电机 CAN 总线状态正常" : "电机 CAN 总线状态异常";
      case 3:
        return result ? "电机本地故障检查通过" : "电机本地故障检查未通过";
      default:
        return std::nullopt;
    }
  }
  if (submodule == 3) {
    switch (info) {
      case 0:
        return result ? "输入主题及订阅有效" : "输入主题或订阅无效";
      case 1:
        return result ? "上游命令有效" : "上游命令无效";
      case 2:
        return result ? "命令时效正常" : "命令已超时";
      case 3:
        if (module == 5) return result ? "功率限制输入有效" : "功率限制输入无效";
        if (module == 6) return result ? "姿态输入有效" : "姿态输入无效或超时";
        if (module == 7) return result ? "热量输入有效" : "热量输入无效或超时";
        return std::nullopt;
      default:
        return std::nullopt;
    }
  }
  if (submodule == 2) {
    switch (info) {
      case 0:
        return result ? "运行状态发布成功" : "运行状态发布失败";
      case 1:
        return result ? "CAN 发送周期配置成功" : "CAN 发送周期配置失败";
      case 2:
        if (module == 6 || module == 7)
          return result ? "共享 CAN 发送锁获取成功" : "共享 CAN 发送锁获取失败";
        return std::nullopt;
      case 3:
        if (module == 6) return result ? "CAN 特殊命令提交成功" : "CAN 特殊命令提交失败";
        return std::nullopt;
      default:
        return std::nullopt;
    }
  }
  return std::nullopt;
}

std::optional<std::string> independent_message(uint8_t module, uint8_t info, bool result)
{
  static constexpr const char * kUsb[][2] = {
    {"USB 服务启动失败", "USB 服务启动成功"}, {"USB 启动条件不满足", "USB 启动条件满足"},
    {"USB 外设初始化失败", "USB 外设初始化成功"}, {"接收回调注册失败", "接收回调注册成功"},
    {"TX 线程启动失败", "TX 线程启动成功"}, {"CDC 连接断开", "CDC 连接已激活"},
    {"接收帧 CRC 校验失败", "接收帧 CRC 校验通过"}, {"接收帧载荷校验失败", "接收帧载荷校验通过"},
    {"接收组帧超时", "接收组帧时限内完成"}, {"接收帧头同步异常", "接收帧头同步成功"},
    {"上行快照提交失败", "上行快照提交成功"}, {"上行整帧写入失败", "上行整帧写入成功"},
    {"写入超时", "整帧写入成功，写入时限恢复"}, {"写入长度不足", "整帧写入成功，写入长度恢复"}};
  static constexpr const char * kRemoter[][2] = {
    {"接收器初始化失败", "接收器初始化成功"}, {"遥控输入离线", "遥控输入在线"},
    {"遥控输入已禁用", "遥控输入已启用"}, {"遥控轮询中断", "遥控轮询恢复"},
    {"PS2 查询启动失败", "PS2 查询启动成功"}, {"PS2 查询超时", "PS2 查询在时限内完成"},
    {"PS2 查询读取失败", "PS2 查询读取成功"}, {"PS2 帧解码失败", "PS2 帧解码成功"},
    {"PS2 取消查询失败", "PS2 取消查询成功"}, {"DR16 串口接收状态异常", "DR16 串口接收状态正常"}};
  static constexpr const char * kImu[][2] = {
    {"BMI088 姿态主题初始化失败", "BMI088 姿态主题初始化成功"},
    {"BMI088 采集服务启动失败", "BMI088 采集服务启动成功"},
    {"BMI088 姿态源离线或故障", "BMI088 姿态源在线"},
    {"BMI088 姿态样本超时", "BMI088 姿态样本有效且未过期"},
    {"BMI088 服务报告超时", "BMI088 服务恢复正常"},
    {"BMI088 服务报告其他故障", "BMI088 服务恢复正常"}, {"", ""}, {"", ""},
    {"BMI270 姿态主题初始化失败", "BMI270 姿态主题初始化成功"},
    {"BMI270 采集服务启动失败", "BMI270 采集服务启动成功"},
    {"BMI270 姿态源离线或故障", "BMI270 姿态源在线"},
    {"BMI270 姿态样本超时", "BMI270 姿态样本有效且未过期"},
    {"BMI270 服务报告超时", "BMI270 服务恢复正常"},
    {"BMI270 服务报告其他故障", "BMI270 服务恢复正常"},
    {"BMI270 启动所需 CAN 资源不可用", "BMI270 启动所需 CAN 资源可用"},
    {"BMI270 接收队列发生丢帧", "BMI270 接收队列丢帧计数未再增加"}};
  static constexpr const char * kRoot[][2] = {
    {"运行状态主题初始化失败", "运行状态主题初始化成功"},
    {"底盘反馈订阅无效", "底盘反馈订阅成功或恢复"},
    {"root 线程启动失败", "root 线程启动成功"},
    {"四槽控制事件标记", "遥控请求 Relax"},
    {"", "遥控请求 Manual"},
    {"", ""},
    {"", "遥控请求 Patrol"},
    {"", "发布 Relax 命令"},
    {"", "发布 Manual 命令"},
    {"", ""},
    {"", "发布 Patrol 命令"},
    {"底盘反馈已过期", "底盘反馈时效正常"},
    {"底盘反馈未就绪", "底盘反馈已就绪"},
    {"底盘命令发布失败", "底盘命令发布成功"},
    {"root 状态发布失败", "root 状态发布成功"},
    {"云台命令发布失败", "云台命令发布成功"}};
  const char * const (*table)[2] = nullptr;
  std::size_t size = 0;
  if (module == 3) {
    table = kUsb;
    size = std::size(kUsb);
  } else if (module == 2) {
    table = kRemoter;
    size = std::size(kRemoter);
  } else if (module == 1) {
    table = kImu;
    size = std::size(kImu);
  } else if (module == 4) {
    table = kRoot;
    size = std::size(kRoot);
  } else {
    return std::nullopt;
  }
  if (info >= size || table[info][result ? 1 : 0][0] == '\0') return std::nullopt;
  return std::string(table[info][result ? 1 : 0]);
}

bool is_control_marker(uint8_t module, uint8_t code)
{
  // root 00110，以及 chassis、gimbal 的 00111 为四槽控制事件标记（log_decode.md 8.10）。
  return (module == 4 && code == 0b00110) ||
         ((module == 5 || module == 6) && code == 0b00111);
}

uint16_t slot_low10(const Record & record)
{
  // 恢复槽位的低 10 位（重要程度 2 + 模块 3 + 码 5），用于控制事件明细。
  return static_cast<uint16_t>((record.severity << 8) | (record.module << 5) | record.code);
}

const char * control_reason_text(uint8_t reason)
{
  static constexpr const char * kReasons[] = {
    "无附加原因", "发布主题锁忙", "发布主题不可用", "上游命令无效",
    "命令过期", "当前配置或方式不支持", "Roll 反馈不可用", "大 Yaw 机械反馈不可用",
    "小 Yaw 机械反馈不可用", "大 Yaw 姿态或稳向不可用", "电机使能提交或更新失败",
    "其他本地执行条件未满足", "因 Relax 结束", "被新请求替换",
    "正常等待大 Yaw 到折叠角", "正常等待当前 Roll 请求到位"};
  return reason < std::size(kReasons) ? kReasons[reason] : nullptr;
}

std::optional<std::string> control_event_message(
  uint8_t module, uint8_t information, bool result, uint8_t reason)
{
  // 正文 = 事件 + 结果，按 log_dic.md「控制指令、回执与执行」合并显示。
  static constexpr const char * kEvents[][16][2] = {
    {  // root（模块 100）
      {"向底盘发送 Relax：发布失败", "向底盘发送 Relax：发布成功"},
      {"向底盘发送非 Relax：发布失败", "向底盘发送非 Relax：发布成功"},
      {"向云台发送 Relax：发布失败", "向云台发送 Relax：发布成功"},
      {"向云台发送非 Relax：发布失败", "向云台发送非 Relax：发布成功"},
      {"发送 Roll 立起：发布失败", "发送 Roll 立起：发布成功"},
      {"发送 Roll 水平：发布失败", "发送 Roll 水平：发布成功"},
      {"发送机械控制方式：发布失败", "发送机械控制方式：发布成功"},
      {"发送大 Yaw 姿态控制方式：发布失败", "发送大 Yaw 姿态控制方式：发布成功"},
      {"发送双 IMU 姿态控制方式：发布失败", "发送双 IMU 姿态控制方式：发布成功"},
      {"", "倒下前开始底盘对齐：进入底盘对齐阶段"},
      {"", "确认底盘已处理零转速指令：底盘已对齐，并有新鲜、有效、闭环激活且与零转速指令相符的反馈"},
      {"倒下行驶：倒下行驶中断", "倒下行驶：确认当前折叠请求就绪，进入或恢复倒下行驶"},
      {"", "结束倒下流程：选择 Relax 或改为立起，结束该次流程"},
      {"倒下前对齐条件：等待反馈或稳向", "倒下前对齐条件：条件首次可用或恢复"},
      {"底盘跟随准入：跟随暂停，原因可区分等待 Roll 和反馈不可用", "底盘跟随准入：首次允许跟随或恢复"},
      {"", ""},
    },
    {  // chassis（模块 101）
      {"", "收到底盘 Relax：首次读取该请求"},
      {"", "收到底盘非 Relax：首次读取该请求"},
      {"底盘 Relax 已应用：本地执行条件未成立", "底盘 Relax 已应用：本地停止主动输出"},
      {"底盘非 Relax 已应用：本地执行受阻或运行中断", "底盘非 Relax 已应用：本地底盘闭环激活"},
      {"", ""}, {"", ""}, {"", ""}, {"", ""},
      {"", ""}, {"", ""}, {"", ""}, {"", ""},
      {"", ""}, {"", ""}, {"", ""}, {"", ""},
    },
    {  // gimbal（模块 110）
      {"", "收到云台 Relax：首次读取该请求"},
      {"", "收到云台非 Relax：首次读取该请求"},
      {"", "收到 Roll 立起：首次读取该请求"},
      {"", "收到 Roll 水平：首次读取该请求"},
      {"", "收到机械控制方式：首次读取该请求"},
      {"", "收到大 Yaw 姿态控制方式：首次读取该请求"},
      {"", "收到双 IMU 姿态控制方式：首次读取该请求"},
      {"云台 Relax 已应用：本地执行条件未成立", "云台 Relax 已应用：本地停止主动输出"},
      {"云台非 Relax 已应用：本地执行受阻或运行中断", "云台非 Relax 已应用：至少一轴形成有效本地控制输出"},
      {"Roll 立起到位：同一有效立起请求下越过离位阈值", "Roll 立起到位：到达当前立起目标"},
      {"Roll 水平到位：同一有效水平请求下越过离位阈值", "Roll 水平到位：下翻已放行并达到水平目标"},
      {"", "放行 Roll 下翻：大 Yaw 到折叠角、Pitch 到下限，允许下个控制周期使用 Roll 水平目标"},
      {"云台折叠就绪：已就绪后丢失 Roll、大 Yaw 或 Pitch 的折叠条件", "云台折叠就绪：Roll 水平到位，大 Yaw 到折叠角，Pitch 到下限"},
      {"Roll 执行条件：等待前置条件，或因命令、反馈、稳向或电机控制异常受阻", "Roll 执行条件：同一请求的阻塞解除"},
      {"云台控制方式支持：配置不支持所请求方式", "云台控制方式支持：有效且未过期的命令通过方式检查"},
      {"", "结束 Roll 请求：当前 Roll 请求被新请求替换，或因 Relax 结束"},
    },
  };

  const int controller = module == 4 ? 0 : module == 5 ? 1 : 2;
  if (information >= 16) return std::nullopt;
  const char * text = kEvents[controller][information][result ? 1 : 0];
  if (text == nullptr || text[0] == '\0') return std::nullopt;

  std::string message = text;
  if (reason != 0) {
    const auto reason_text = control_reason_text(reason);
    if (reason_text) message += fmt::format("，原因：{}", reason_text);
  }
  return message;
}

std::string normal_message(const Record & record)
{
  const bool result = (record.code & 1) != 0;
  const bool controller = is_controller(record.module);
  const auto submodule = controller ? static_cast<uint8_t>((record.code >> 3) & 3) : 0;
  const auto info = controller ? static_cast<uint8_t>((record.code >> 1) & 3)
                               : static_cast<uint8_t>((record.code >> 1) & 0x0F);
  std::optional<std::string> message = controller
                                         ? controller_message(record.module, submodule, info, result)
                                         : independent_message(record.module, info, result);
  return message ? *message : fmt::format("未定义日志码 0b{}", binary_code(record.code));
}

std::string line(
  uint16_t packet_time, uint8_t offset, uint8_t severity, uint8_t module,
  const char * group, const std::string & message)
{
  const auto time = static_cast<uint16_t>((packet_time + offset) % 60000);
  return fmt::format(
    "[{:02}.{:03}] {} [{}]{} {}", time / 1000, time % 1000, severity_text(severity),
    module_text(module), group ? fmt::format("[{}]", group) : "", message);
}

std::optional<std::string> extension_message(
  uint8_t owner_module, uint8_t group, uint8_t detail)
{
  if (group == 0) {
    if ((detail & 0x11) != 0x01) return std::nullopt;
    const auto r = (detail >> 3) & 1;
    const auto a = (detail >> 2) & 1;
    const auto n = (detail >> 1) & 1;
    return fmt::format(
      "模式已切换：{}，{}，{}", r ? "Relax" : "非 Relax", a ? "自瞄参与" : "自瞄未参与",
      n ? "导航参与" : "导航未参与");
  }
  if (group == 1) {
    static constexpr const char * kNames[][4] = {
      {"左前轮", "右前轮", "左后轮", "右后轮"},
      {"big_yaw", "pitch", "small_yaw", "roll"},
      {"left_friction", "right_friction", "trigger", "reserved"}};
    const auto controller = owner_module == 5 ? 0u : owner_module == 6 ? 1u : 2u;
    const auto motor = kNames[controller][detail & 3];
    const auto reason = (detail >> 2) & 7;
    if (owner_module != 6 && reason == 4) return std::nullopt;
    static constexpr const char * kReasons[] = {
      "注册失败", "反馈未就绪", "CAN 总线状态异常", "控制更新失败", "DM 电机反馈故障"};
    if (static_cast<std::size_t>(reason) >= std::size(kReasons) ||
        (owner_module == 7 && (detail & 3) == 3))
      return std::nullopt;
    // chassis 使用中文名称，英文电机名称与原因之间需要显式空格。
    return owner_module == 5 ? fmt::format("{}{}", motor, kReasons[reason])
                             : fmt::format("{} {}", motor, kReasons[reason]);
  }
  static constexpr std::array<std::pair<uint8_t, const char *>, 6> kRx = {{
    {0b00000, "输入主题初始化失败"}, {0b00010, "上游命令无效"},
    {0b00100, "附加输入无效"}, {0b00110, "订阅无效"},
    {0b01000, "附加输入超时"}, {0b01110, "命令超时"}}};
  static constexpr std::array<std::pair<uint8_t, const char *>, 5> kTx = {{
    {0b00000, "输出主题初始化失败"}, {0b00010, "状态发布失败"},
    {0b00100, "共享发送锁不可用"}, {0b00110, "CAN 请求提交失败"},
    {0b01000, "发送周期配置失败"}}};
  if (group == 2) {
    // 扩展发送明细对全部 controller 通用（log_decode.md 9.2），不再按模块裁剪。
    for (const auto & entry : kTx) {
      if (entry.first == detail) return std::string(entry.second);
    }
  } else if (group == 3) {
    // chassis 的 1xxxx 明细按 log_decode.md 8.5 专用表解码，其余模块保留。
    if (owner_module == 5 && (detail & 0x10)) {
      static constexpr std::array<const char *, 16> kChassisRx = {{
        "上游命令无效，遥控输入无效", "上游命令无效，云台状态快照过期",
        "上游命令无效，大 Yaw 轴反馈过期", "上游命令无效，尚未收到云台状态快照",
        "上游命令无效，大 Yaw 电机反馈状态异常", "上游命令无效，大 Yaw 编码器位置非有限",
        "上游命令无效，底盘状态快照过期", "上游命令无效，尚未收到底盘状态快照",
        "上游命令无效，底盘电机反馈状态异常", "上游命令无效，底盘四轮反馈未就绪",
        "上游命令无效，遥控有效帧过期", "上游命令无效，遥控轮询中断",
        "上游命令无效，PS2 查询超时", "上游命令无效，遥控接收故障",
        "上游命令无效，遥控已禁用", "上游命令无效，遥控输入未就绪"}};
      return std::string(kChassisRx[detail & 0x0F]);
    }
    for (const auto & entry : kRx) {
      if (entry.first == detail) return std::string(entry.second);
    }
  }
  return std::nullopt;
}

std::string raw_text(const std::array<uint8_t, kGimbalLogPacketSize> & packet)
{
  std::string text = "[MCU-RAW]";
  for (const auto byte : packet) text += fmt::format(" {:02X}", byte);
  return text;
}
}  // namespace

GimbalLog::GimbalLog(const YAML::Node & config)
{
  if (!config) return;
  if (!config.IsMap()) {
    tools::logger()->error("[YAML] gimbal_log must be a map.");
    std::exit(1);
  }
  enabled_ = config["enable"] ? config["enable"].as<bool>() : false;
  min_severity_ = config["min_severity"] ? severity_code(config["min_severity"]) : 0;
  if (min_severity_ < 0 || min_severity_ > 3) {
    tools::logger()->error("[YAML] gimbal_log.min_severity must be 0, 1, 2, or 3.");
    std::exit(1);
  }
  modules_ = read_list(config, "modules", module_code);
  submodules_ = read_list(config, "submodules", submodule_code);
  const auto result = config["result_filter"] ? config["result_filter"].as<std::string>() : "all";
  if (result == "all") result_filter_ = ResultFilter::All;
  else if (result == "success") result_filter_ = ResultFilter::Success;
  else if (result == "failure" || result == "fail") result_filter_ = ResultFilter::Failure;
  else {
    tools::logger()->error("[YAML] gimbal_log.result_filter must be all, success, or failure.");
    std::exit(1);
  }
  raw_packet_ = config["raw_packet"] ? config["raw_packet"].as<bool>() : false;
  if (enabled_) output_thread_ = std::thread(&GimbalLog::output_loop, this);
}

GimbalLog::~GimbalLog()
{
  quit_ = true;
  if (output_thread_.joinable()) output_thread_.join();
}

void GimbalLog::submit(const std::array<uint8_t, kGimbalLogPacketSize> & packet)
{
  if (!enabled_) return;
  // The receive thread only copies the fixed-size frame into a bounded queue.
  // Decoding, formatting and logging happen in output_loop().
  queue_.push(packet);
}

void GimbalLog::decode_and_output(const Packet & packet)
{
  std::array<Slot, kGimbalLogSlotCount> slots{};
  const auto packet_time = static_cast<uint16_t>(packet[1]) |
                           (static_cast<uint16_t>(packet[2]) << 8);
  for (std::size_t i = 0; i < slots.size(); ++i) {
    const auto byte_offset = 3 + i * 2;
    const auto value = static_cast<uint16_t>(packet[byte_offset]) |
                       (static_cast<uint16_t>(packet[byte_offset + 1]) << 8);
    if ((value & 0x8000u) == 0) continue;

    const auto offset = static_cast<uint8_t>((value >> 10) & 0x1F);
    if (offset >= 20) continue;
    slots[i] = Record{i, offset, static_cast<uint8_t>((value >> 8) & 0x03),
                      static_cast<uint8_t>((value >> 5) & 0x07),
                      static_cast<uint8_t>(value & 0x1F)};
  }

  std::ostringstream plain_text;
  std::ostringstream colored_text;
  int highest = 0;
  bool wrote = false;
  auto append = [&](const std::string & value, int severity) {
    if (wrote) {
      plain_text << "\n";
      colored_text << "\n";
    }
    plain_text << "                          [MCU]  " << value;
    colored_text << "                          [MCU]  "
                 << colorize_severity(value, static_cast<uint8_t>(severity));
    wrote = true;
    highest = std::max(highest, severity);
  };

  for (std::size_t i = 0; i < slots.size(); ++i) {
    if (!slots[i]) continue;
    const auto record = *slots[i];

    if (is_control_marker(record.module, record.code)) {
      const bool control_allowed =
        record.severity >= min_severity_ && contains(modules_, record.module);
      const bool complete =
        i + 3 < slots.size() && slots[i + 1] && slots[i + 2] && slots[i + 3] &&
        slots[i + 1]->offset == record.offset &&
        slots[i + 2]->offset == record.offset &&
        slots[i + 3]->offset == record.offset;

      if (complete) {
        const auto lo = slot_low10(*slots[i + 1]);
        const auto hi = slot_low10(*slots[i + 2]);
        const auto detail = slot_low10(*slots[i + 3]);
        if (lo < 0x100 && hi < 0x100 && detail < 0x200) {
          const auto id = lo | (hi << 8);
          const auto reason = static_cast<uint8_t>((detail >> 5) & 0x0F);
          const auto information = static_cast<uint8_t>((detail >> 1) & 0x0F);
          const auto result = (detail & 1) != 0;
          auto message = control_event_message(record.module, information, result, reason);
          if (id == 0 || !message) {
            message = fmt::format(
              "控制事件 id=0x{:04X} info=0b{:04b} result={}", id, information, result ? 1 : 0);
          }
          if (control_allowed) {
            append(
              line(
                packet_time, record.offset, record.severity, record.module, nullptr,
                *message),
              record.severity);
          }
          i += 3;
          continue;
        }
      }

      if (control_allowed) {
        append(
          line(
            packet_time, record.offset, record.severity, record.module, nullptr,
            "控制事件明细缺失"),
          record.severity);
      }
      continue;
    }

    const bool marker = is_controller(record.module) && record.code == 0b00110;

    if (marker) {
      const bool marker_allowed =
        record.severity >= min_severity_ && contains(modules_, record.module);
      const bool has_detail =
        i + 1 < slots.size() && slots[i + 1] && slots[i + 1]->module < 4;

      // The marker is always the first physical line.  A valid 0xx next slot
      // belongs to it and is consumed even when a configured filter hides it.
      if (marker_allowed) {
        append(
          line(packet_time, record.offset, record.severity, record.module, nullptr, "见下一条"),
          record.severity);
        if (has_detail) {
          const auto detail = *slots[i + 1];
          if (contains(submodules_, detail.module)) {
            const auto message = extension_message(record.module, detail.module, detail.code);
            append(
              line(
                packet_time, record.offset, record.severity, record.module,
                group_text(detail.module),
                message ? *message
                         : fmt::format("未定义扩展明细码 0b{}", binary_code(detail.code))),
              record.severity);
          }
        } else {
          append(
            line(packet_time, record.offset, record.severity, record.module, nullptr, "明细缺失"),
            record.severity);
        }
      }

      // Pairing is based on physical slots, never on a compressed valid list.
      if (has_detail) ++i;
      continue;
    }

    const bool success = (record.code & 0x01) != 0;
    if (record.severity < min_severity_ || !contains(modules_, record.module) ||
        !result_allowed(result_filter_, success))
      continue;

    const auto group =
      is_controller(record.module) ? static_cast<uint8_t>((record.code >> 3) & 0x03) : 0;
    if (is_controller(record.module) && !contains(submodules_, group)) continue;
    append(
      line(
        packet_time, record.offset, record.severity, record.module,
        is_controller(record.module) && group != 0 ? submodule_text(group) : nullptr,
        normal_message(record)),
      record.severity);
  }

  if (raw_packet_) append(raw_text(packet), highest);
  if (!wrote) return;
  const auto level = highest >= 3 ? spdlog::level::err
                     : highest == 2 ? spdlog::level::warn
                     : highest == 1 ? spdlog::level::info
                                    : spdlog::level::debug;
  tools::log_with_console_color(
    level, fmt::format("[MCU]\n{}", plain_text.str()),
    fmt::format("[MCU]\n{}", colored_text.str()));
}

void GimbalLog::output_loop()
{
  Packet packet;
  while (!quit_ || !queue_.empty()) {
    if (!queue_.pop_for(packet, std::chrono::milliseconds(100))) continue;
    decode_and_output(packet);
  }
}
}  // namespace io
