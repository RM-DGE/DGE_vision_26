#include "io/ros2/mcu_ros_bridge.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <stdexcept>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sp_msgs/msg/mcu_status.hpp"
#include "tools/logger.hpp"

namespace io
{
namespace
{
using Clock = std::chrono::steady_clock;

Clock::duration period(double hz)
{
  if (!(hz > 0)) throw std::invalid_argument("ROS publish rate must be positive");
  return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / hz));
}

// 上行协议没有电控时钟。保留原始接收时间，重复发布状态时不刷新时间戳。
rclcpp::Time stamp(Clock::time_point received)
{
  const auto age = Clock::now() - received;
  const auto time = std::chrono::system_clock::now().time_since_epoch() - age;
  return rclcpp::Time(std::chrono::duration_cast<std::chrono::nanoseconds>(time).count());
}

sensor_msgs::msg::Imu imu_message(const ImuSample & sample, const std::string & frame_id)
{
  sensor_msgs::msg::Imu msg;
  msg.header.stamp = stamp(sample.timestamp);
  msg.header.frame_id = frame_id;
  const auto q = sample.q.normalized();
  msg.orientation.w = q.w();
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation_covariance[0] = 1e-4;
  msg.orientation_covariance[4] = 1e-4;
  msg.orientation_covariance[8] = 1e-4;
  // 电控只提供四元数。
  msg.angular_velocity_covariance[0] = -1;
  msg.linear_acceleration_covariance[0] = -1;
  return msg;
}
}  // namespace

McuRosBridge::McuRosBridge(CBoardBase & board, const std::string & config_path) : board_(board)
{
  thread_ = std::thread(&McuRosBridge::run, this, config_path);
  board_.set_imu_observer([this](const ImuSample & sample) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (lock) imu_ = sample;
  });
  board_.set_status_observer([this](const StatusSample & sample) {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (lock) status_ = sample;
  });
}

McuRosBridge::~McuRosBridge()
{
  board_.set_imu_observer(nullptr);
  board_.set_status_observer(nullptr);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quit_ = true;
  }
  wake_.notify_one();
  thread_.join();
}

void McuRosBridge::run(const std::string & config_path)
try {
  const auto config = YAML::LoadFile(config_path)["ros2"];
  const auto imu_period = period(config["imu_publish_rate"].as<double>());
  const auto status_period = period(config["status_publish_rate"].as<double>());
  const auto timeout_ms = config["status_online_timeout_ms"].as<double>();
  const auto frame_id = config["imu_frame_id"].as<std::string>();

  // 使用独立上下文，不改动主程序的 SIGINT 处理。
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  rclcpp::Node node(
    config["node_name"].as<std::string>(), rclcpp::NodeOptions().context(context));
  auto imu_pub = node.create_publisher<sensor_msgs::msg::Imu>(
    config["imu_topic"].as<std::string>(), rclcpp::SensorDataQoS().keep_last(5));
  auto status_pub = node.create_publisher<sp_msgs::msg::McuStatus>(
    config["status_topic"].as<std::string>(), rclcpp::QoS(1).reliable());
  tools::logger()->info(
    "[ROS2] MCU -> navigation: {} {}", imu_pub->get_topic_name(), status_pub->get_topic_name());

  auto next_imu = Clock::now();
  auto next_status = next_imu;
  Clock::time_point last_imu{};
  Clock::time_point last_status{};
  sp_msgs::msg::McuStatus msg;
  msg.header.frame_id = "base_link";
  while (true) {
    ImuSample imu;
    StatusSample status;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      if (wake_.wait_until(lock, std::min(next_imu, next_status), [this] { return quit_; })) break;
      imu = imu_;
      status = status_;
    }

    // 所有 DDS 操作都在锁外执行。发布延迟时直接跳到下一周期，不补发历史样本。
    const auto now = Clock::now();
    if (now >= next_imu) {
      next_imu = now + imu_period;
      if (imu.timestamp != last_imu) {
        imu_pub->publish(imu_message(imu, frame_id));
        last_imu = imu.timestamp;
      }
    }
    if (now < next_status) continue;
    next_status = now + status_period;
    if (status.timestamp == Clock::time_point{}) continue;

    if (status.timestamp != last_status) {
      msg.header.stamp = stamp(status.timestamp);
      msg.bullet_speed = status.bullet_speed;
      msg.mode = status.mode;
      msg.shoot_mode = status.shoot_mode;
      msg.ft_angle = status.ft_angle;
      last_status = status.timestamp;
    }
    using Milliseconds = std::chrono::duration<double, std::milli>;
    msg.online = Milliseconds(now - status.timestamp).count() < timeout_ms;
    msg.imu_age_ms =
      imu.timestamp == Clock::time_point{} ? 1e9 : Milliseconds(now - imu.timestamp).count();
    status_pub->publish(msg);
    ++msg.seq;
  }
  context->shutdown("sentry stopped");
} catch (const std::exception & e) {
  tools::logger()->error("[ROS2] MCU publisher stopped: {}", e.what());
}

}  // namespace io
