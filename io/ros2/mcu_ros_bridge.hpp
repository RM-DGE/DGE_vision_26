#ifndef IO__ROS2__MCU_ROS_BRIDGE_HPP
#define IO__ROS2__MCU_ROS_BRIDGE_HPP

#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include "io/cboard.hpp"

namespace io
{
// 只向导航转发电控上行数据。串口线程不等待 ROS，导航只取最新样本。
class McuRosBridge
{
public:
  McuRosBridge(CBoardBase & board, const std::string & config_path);
  ~McuRosBridge();

  McuRosBridge(const McuRosBridge &) = delete;
  McuRosBridge & operator=(const McuRosBridge &) = delete;

private:
  void run(const std::string & config_path);

  CBoardBase & board_;
  std::mutex mutex_;
  std::condition_variable wake_;
  ImuSample imu_;
  StatusSample status_;
  bool quit_ = false;
  std::thread thread_;
};

}  // namespace io

#endif  // IO__ROS2__MCU_ROS_BRIDGE_HPP
