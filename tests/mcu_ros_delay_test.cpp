// 哨兵电控上行测试。默认模拟下位机，real 模式只读串口。
#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "io/cboard.hpp"
#include "io/ros2/mcu_ros_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sp_msgs/msg/mcu_status.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"

namespace
{
using namespace std::chrono_literals;

double percentile(std::vector<double> values, double p)
{
  if (values.empty()) return std::nan("");
  std::sort(values.begin(), values.end());
  const auto index = static_cast<std::size_t>(
    std::min<double>(values.size() - 1, std::max<double>(0, p * (values.size() - 1))));
  return values[index];
}

void print_stats(const std::string & name, const std::vector<double> & values)
{
  if (values.empty()) {
    fmt::print("[delay] {:20s} no samples\n", name);
    return;
  }
  fmt::print(
    "[delay] {:20s} n={:6d}  p50={:8.3f} ms  p90={:8.3f} ms  p99={:8.3f} ms  max={:8.3f} ms\n",
    name, static_cast<int>(values.size()), percentile(values, 0.50), percentile(values, 0.90),
    percentile(values, 0.99), percentile(values, 1.0));
}

// 只在测试主线程注册回调和产生样本。
class FakeBoard : public io::CBoardBase
{
public:
  void set_imu_observer(io::ImuObserver observer) override { imu_ = std::move(observer); }
  void set_status_observer(io::StatusObserver observer) override { status_ = std::move(observer); }
  void send(io::Command) const override { throw std::logic_error("Unexpected ROS write"); }

  void feed(std::chrono::steady_clock::time_point now)
  {
    imu_({Eigen::Quaterniond::Identity(), now});
    if (now >= next_status_) {
      status_({25.0, 1, 0, 0.0, now});
      next_status_ = now + 20ms;
    }
  }

private:
  io::ImuObserver imu_;
  io::StatusObserver status_;
  std::chrono::steady_clock::time_point next_status_{};
};

}  // namespace

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{config-path c  | configs/sentry.yaml | yaml配置文件路径}"
  "{duration d     | 10                  | 测试时长（秒）}"
  "{rate r         | 1000                | 模拟下位机 IMU 频率（Hz）}"
  "{mode m         | loopback            | loopback 或 real}";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("config-path");
  const auto duration_s = cli.get<double>("duration");
  const auto rate_hz = cli.get<double>("rate");
  const auto mode = cli.get<std::string>("mode");

  fmt::print(
    "[info] config={} duration={} s rate={} Hz mode={}\n", config_path, duration_s, rate_hz, mode);

  if (!cli.check() || (mode != "loopback" && mode != "real") || !(rate_hz > 0 && duration_s > 0)) {
    cli.printMessage();
    return 2;
  }

  using Clock = std::chrono::steady_clock;
  tools::Exiter exiter;
  tools::logger()->info("[test] one-way MCU telemetry");
  const auto config = YAML::LoadFile(config_path)["ros2"];
  rclcpp::init(
    0, nullptr, rclcpp::InitOptions().auto_initialize_logging(false),
    rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<rclcpp::Node>("dge_mcu_delay_test");
  std::vector<double> imu_delays, status_delays;
  bool online = false;
  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>(
    config["imu_topic"].as<std::string>(), rclcpp::SensorDataQoS(),
    [&](sensor_msgs::msg::Imu::SharedPtr msg) {
      imu_delays.push_back((node->now() - rclcpp::Time(msg->header.stamp)).seconds() * 1000);
    });
  auto status_sub = node->create_subscription<sp_msgs::msg::McuStatus>(
    config["status_topic"].as<std::string>(), rclcpp::QoS(1).reliable(),
    [&](sp_msgs::msg::McuStatus::SharedPtr msg) {
      online = msg->online;
      status_delays.push_back((node->now() - rclcpp::Time(msg->header.stamp)).seconds() * 1000);
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  FakeBoard fake;
  std::unique_ptr<io::CBoard> serial;
  if (mode == "real") serial = std::make_unique<io::CBoard>(config_path);
  io::CBoardBase & board = serial ? static_cast<io::CBoardBase &>(*serial) : fake;
  io::McuRosBridge bridge(board, config_path);
  const auto start = Clock::now();
  const auto period = std::chrono::duration<double>(1.0 / rate_hz);
  auto next = start;
  while (!exiter.exit() && Clock::now() - start < std::chrono::duration<double>(duration_s)) {
    if (!serial) fake.feed(Clock::now());
    executor.spin_some();
    next += std::chrono::duration_cast<Clock::duration>(period);
    std::this_thread::sleep_until(next);
  }
  print_stats("imu uplink", imu_delays);
  print_stats("status uplink", status_delays);
  fmt::print("[stats] online={}\n", online);
  rclcpp::shutdown();
  return online && !imu_delays.empty() && !status_delays.empty() ? 0 : 1;
}
