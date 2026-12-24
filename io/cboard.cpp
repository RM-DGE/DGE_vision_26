#include "cboard.hpp"

#include <utility>

#include "Daedalus/daedalus_cboard.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{

std::unique_ptr<CBoardBase> make_cboard(const std::string & config_path)
{
  const auto name = YAML::LoadFile(config_path)["cboard_name"].as<std::string>();
  if (name == "daedalus") return std::make_unique<DaedalusCBoard>(config_path);
  if (name == "cboard") return std::make_unique<CBoard>(config_path);
  throw std::invalid_argument("Unknown cboard_name: " + name);
}

// 初始化C板通信
CBoard::CBoard(const std::string & config_path)
: serial_(
    read_yaml(config_path), read_baudrate(config_path),
    std::bind(&CBoard::callback, this, std::placeholders::_1))
{
  tools::logger()->info("[Cboard] Opened; alignment waits for real IMU samples.");
}

// 根据给定的时间戳，通过插值计算出该时刻对应的 IMU 四元数
tools::time_sync::ImuQuery CBoard::imu_query(
  std::chrono::steady_clock::time_point timestamp, double max_gap_ms, double max_wait_ms)
{
  if (imu_generation_.load() != serial_.connection_generation()) return {};
  return imu_buffer_.wait_query(timestamp, max_gap_ms, max_wait_ms);
}

tools::time_sync::ImuQuery CBoard::latest_imu()
{
  const auto generation = serial_.connection_generation();
  if (imu_generation_.load() != generation) return {};
  auto sample = imu_buffer_.latest();
  if (imu_generation_.load() != generation || serial_.connection_generation() != generation)
    return {};
  return sample;
}

// 发送控制指令到C板
void CBoard::send(Command command) const
{
  const auto data = CBoardProtocol::encode_control(command);
  try {
    serial_.write(data);
  } catch (const std::exception & e) {
    tools::logger()->warn("Serial write failed: {}", e.what());
  }
}

// 接收串口原始字节流，交由协议层拆包后分发业务处理
void CBoard::callback(const std::vector<uint8_t> & chunk)
{
  if (chunk.empty()) return;

  const auto generation = serial_.connection_generation();
  if (generation != imu_generation_.load()) {
    protocol_.reset();
    imu_buffer_.clear();
    imu_generation_ = generation;
  }

  protocol_.feed(
    chunk, [this](const IMUDataFrame & frame) { handle_imu_frame(frame); },
    [this](const StatusDataFrame & frame) { handle_status_frame(frame); });
}

void CBoard::handle_imu_frame(const IMUDataFrame & data)
{
  const auto timestamp = std::chrono::steady_clock::now();
  const double w = data.w / 10000.0;
  const double x = data.x / 10000.0;
  const double y = data.y / 10000.0;
  const double z = data.z / 10000.0;

  const double norm_sq = x * x + y * y + z * z + w * w;
  if (std::abs(norm_sq - 1.0) > 0.1) {
    tools::logger()->warn("Invalid quaternion norm: {:.4f}", norm_sq);
    return;
  }

  const Eigen::Quaterniond q{w, x, y, z};
  if (!imu_buffer_.push({timestamp, q})) {
    tools::logger()->warn("Rejected invalid or non-monotonic IMU receive sample");
    return;
  }

  // ROS 桥接层观察者：只做 mailbox 更新，不在这里 publish。
  {
    std::lock_guard<std::mutex> lock(observer_mutex_);
    if (imu_observer_) {
      imu_observer_(ImuSample{q, timestamp});
    }
  }
}

void CBoard::handle_status_frame(const StatusDataFrame & data)
{
  const auto timestamp = std::chrono::steady_clock::now();
  const double speed = data.bullet_speed / 100.0;
  bullet_speed = speed;
  const int m = data.mode;
  if (m >= 0 && m < static_cast<int>(MODES.size())) mode = Mode(m);
  shoot_mode = data.ShootMode;
  ft_angle = data.ft_angle / 10000.0;

  // ROS 桥接层观察者：状态低频，直接拷贝即可。
  {
    std::lock_guard<std::mutex> lock(observer_mutex_);
    if (status_observer_) {
      status_observer_(
        StatusSample{speed, static_cast<int>(mode), shoot_mode, ft_angle, timestamp});
    }
  }

  static auto last_log_time = std::chrono::steady_clock::time_point::min();
  if (tools::delta_time(timestamp, last_log_time) >= 1.0) {
    tools::logger()->info(
      "[CBoard] Speed: {:.2f}, Mode: {}, Shoot: {}", speed, MODES[static_cast<int>(mode)],
      shoot_mode);
    last_log_time = timestamp;
  }
}

void CBoard::set_imu_observer(ImuObserver observer)
{
  std::lock_guard<std::mutex> lock(observer_mutex_);
  imu_observer_ = std::move(observer);
}

void CBoard::set_status_observer(StatusObserver observer)
{
  std::lock_guard<std::mutex> lock(observer_mutex_);
  status_observer_ = std::move(observer);
}

std::string CBoard::read_yaml(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  return yaml["serial_device"].as<std::string>();
}

int CBoard::read_baudrate(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  if (!yaml["serial_baudrate"]) {
    return 115200;
  }
  return yaml["serial_baudrate"].as<int>();
}

}  // namespace io
