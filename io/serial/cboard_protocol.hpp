/**
 * @file cboard_protocol.hpp
 * @brief CBoard 串口协议定义、封包编码与滑动窗口拆包器（CBoardProtocol）
 *
 * 分层位置：串口通信栈第 3 层（协议层，零硬件依赖，可独立离线单元测试）
 *   io/serial/socketserial.hpp           (纯字节流传输层)
 *     -> io/serial/cboard_protocol.hpp   (本文件：帧定义、拆包、编码)
 *     -> io/cboard.hpp/.cpp              (业务层)
 *
 * 协议帧格式（小端序，1 字节对齐）：
 *   1. 上行 IMU 帧（10 字节）：
 *      [0xAA] [w, x, y, z: int16_t * 10000] [0xDD]
 *   2. 上行状态帧（9 字节，无帧尾）：
 *      [0xBB] [bullet_speed*100, mode, shoot_mode, ft_angle*10000: int16_t]
 *   3. 下行控制帧（16 字节，小端）：
 *      [0xCC] [control: u8] [shoot: u8] [yaw*10000: i16] [pitch*10000: i16]
 *          [yaw_vel*1000: i16] [pitch_vel*1000: i16] [yaw_acc*100: i16] [pitch_acc*100: i16] [0xEE]
 *   4. 上行透传跳过帧（29 字节）：
 *      [0x5A] ... [0x0D]（ROS 雷达底盘包，CBoard 不消费，整帧跳过防载荷干扰）
 *   5. 导航下行帧（暂定 8 字节，导航 → hhh → 电控）
 *      [0xA5] [vx, vy, wz: int16_t * 1000] [0x0D]
 */

#ifndef IO__SERIAL__CBOARD_PROTOCOL_HPP
#define IO__SERIAL__CBOARD_PROTOCOL_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

#include "io/command.hpp"

namespace io
{

// CBoard 串口协议常量
inline constexpr std::uint8_t kImuHeader = 0xAA;
inline constexpr std::uint8_t kImuTail = 0xDD;

inline constexpr std::uint8_t kStatusHeader = 0xBB;

inline constexpr std::uint8_t kControlHeader = 0xCC;
inline constexpr std::uint8_t kControlTail = 0xEE;

inline constexpr std::uint8_t kLidarHeader = 0x5A;
inline constexpr std::uint8_t kLidarTail = 0x0D;
inline constexpr std::size_t kLidarFrameSize = 29;

inline constexpr std::uint8_t kNavHeader = 0xA5;
inline constexpr std::uint8_t kNavTail = 0x0D;

#pragma pack(push, 1)
struct IMUDataFrame  // 上行 IMU 帧（10 字节）
{
  std::uint8_t header;
  std::int16_t w;
  std::int16_t x;
  std::int16_t y;
  std::int16_t z;
  std::uint8_t tail;
};

struct StatusDataFrame  // 上行状态帧（9 字节，无帧尾）
{
  std::uint8_t header;
  std::int16_t bullet_speed;  // 射速
  std::int16_t mode;          // 模式
  std::int16_t ShootMode;
  std::int16_t ft_angle;
};

struct ControlDataFrame  // 下行控制帧（16 字节，小端）
{
  std::uint8_t header;
  std::uint8_t control;  // 控制使能
  std::uint8_t shoot;    // 射击使能
  std::int16_t yaw;      // rad * 10000
  std::int16_t pitch;    // rad * 10000
  std::int16_t yaw_vel;    // rad/s * 1000
  std::int16_t pitch_vel;  // rad/s * 1000
  std::int16_t yaw_acc;    // rad/s² * 100
  std::int16_t pitch_acc;  // rad/s² * 100
  std::uint8_t tail;
};

struct NavCommandFrame  // 导航下行帧（暂定 8 字节）
{
  std::uint8_t header = kNavHeader;
  std::int16_t vx = 0;  // 纵向速度，mm/s
  std::int16_t vy = 0;  // 横向速度，mm/s
  std::int16_t wz = 0;  // 绕 Z 轴角速度，mrad/s
  std::uint8_t tail = kNavTail;
};
#pragma pack(pop)

static_assert(sizeof(IMUDataFrame) == 10, "IMUDataFrame must be 10 bytes");
static_assert(sizeof(StatusDataFrame) == 9, "StatusDataFrame must be 9 bytes");
static_assert(sizeof(ControlDataFrame) == 16, "ControlDataFrame must be 16 bytes");
static_assert(sizeof(NavCommandFrame) == 8, "NavCommandFrame must be 8 bytes");

// 纯协议编解码与滑动窗口拆包器（无硬件依赖，可离线单元测试）
class CBoardProtocol
{
public:
  using ImuFrameCallback = std::function<void(const IMUDataFrame &)>;
  using StatusFrameCallback = std::function<void(const StatusDataFrame &)>;

  void reset() { rx_buffer_.clear(); }

  // 编码下行控制帧（含 int16_t 限幅，防止角度超范围溢出反号）
  static std::vector<std::uint8_t> encode_control(const Command & command)
  {
    ControlDataFrame frame{};
    frame.header = kControlHeader;
    frame.control = command.control ? 1 : 0;
    frame.shoot = command.shoot ? 1 : 0;
    frame.yaw = clamp_scaled_i16(command.yaw, 10000.0);
    frame.pitch = clamp_scaled_i16(command.pitch, 10000.0);
    if (command.control) {
      frame.yaw_vel = clamp_scaled_i16(command.yaw_vel, 1000.0);
      frame.pitch_vel = clamp_scaled_i16(command.pitch_vel, 1000.0);
      frame.yaw_acc = clamp_scaled_i16(command.yaw_acc, 100.0);
      frame.pitch_acc = clamp_scaled_i16(command.pitch_acc, 100.0);
    }
    frame.tail = kControlTail;

    std::vector<std::uint8_t> bytes(sizeof(frame));
    std::memcpy(bytes.data(), &frame, sizeof(frame));
    return bytes;
  }

  // vx、vy 输入 m/s，wz 输入 rad/s。
  static std::vector<std::uint8_t> encode_nav(double vx, double vy, double wz)
  {
    NavCommandFrame frame{};
    frame.vx = clamp_scaled_i16(vx, 1000.0);
    frame.vy = clamp_scaled_i16(vy, 1000.0);
    frame.wz = clamp_scaled_i16(wz, 1000.0);

    std::vector<std::uint8_t> bytes(sizeof(frame));
    std::memcpy(bytes.data(), &frame, sizeof(frame));
    return bytes;
  }

  // 喂入串口原始字节流，按协议拆包并触发对应回调
  void feed(
    const std::vector<std::uint8_t> & chunk, const ImuFrameCallback & on_imu,
    const StatusFrameCallback & on_status)
  {
    rx_buffer_.insert(rx_buffer_.end(), chunk.begin(), chunk.end());

    while (!rx_buffer_.empty()) {
      const std::uint8_t header = rx_buffer_[0];

      if (header == kImuHeader) {
        if (rx_buffer_.size() < sizeof(IMUDataFrame)) break;
        if (rx_buffer_[sizeof(IMUDataFrame) - 1] == kImuTail) {
          IMUDataFrame frame{};
          std::memcpy(&frame, rx_buffer_.data(), sizeof(IMUDataFrame));
          rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + sizeof(IMUDataFrame));
          if (on_imu) on_imu(frame);
        } else {
          rx_buffer_.erase(rx_buffer_.begin());
        }
      } else if (header == kStatusHeader) {
        if (rx_buffer_.size() < sizeof(StatusDataFrame)) break;
        StatusDataFrame frame{};
        std::memcpy(&frame, rx_buffer_.data(), sizeof(StatusDataFrame));
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + sizeof(StatusDataFrame));
        if (on_status) on_status(frame);
      } else if (header == kLidarHeader) {
        // ROS 雷达包（29 字节，尾 0x0D）：CBoard 不消费，完整跳过防止载荷干扰后续帧头
        if (rx_buffer_.size() < kLidarFrameSize) break;
        if (rx_buffer_[kLidarFrameSize - 1] == kLidarTail) {
          rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + kLidarFrameSize);
        } else {
          rx_buffer_.erase(rx_buffer_.begin());
        }
      } else {
        // 丢弃无效字节（含不该由上位机收到的 0xCC）并继续滑动
        rx_buffer_.erase(rx_buffer_.begin());
      }
    }

    if (rx_buffer_.size() > kMaxBufferBytes) rx_buffer_.clear();
  }

private:
  static constexpr std::size_t kMaxBufferBytes = 256;

  static std::int16_t clamp_scaled_i16(double value, double scale)
  {
    if (!std::isfinite(value)) return 0;
    const double scaled = std::round(value * scale);
    const double clamped = std::clamp(scaled, -32767.0, 32767.0);
    return static_cast<std::int16_t>(clamped);
  }

  std::vector<std::uint8_t> rx_buffer_;
};

}  // namespace io

#endif  // IO__SERIAL__CBOARD_PROTOCOL_HPP
