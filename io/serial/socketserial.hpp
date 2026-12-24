/**
 * @file socketserial.hpp
 * @brief 多线程纯字节流串口传输层（SerialPortMultithread）
 *
 * 分层位置：串口通信栈第 2 层（异步传输层）
 *   io/serial/serial_port.hpp         (底层 POSIX 串口封装)
 *     -> io/serial/socketserial.hpp   (本文件：异步收发、断线重连、连接代次)
 *     -> io/serial/cboard_protocol.hpp(CBoard 协议编解码与拆包)
 *     -> io/cboard.hpp/.cpp           (业务层)
 *
 * 职责边界：
 *   - 维护独立读/写线程，收到原始字节块后直接通过 rx_handler_ 透传给上层；
 *   - 负责断线自动重连（每 2 s 重试）并递增 connection_generation_，丢弃旧连接残留写请求；
 *   - 写队列限制最大深度（kMaxWriteQueueSize），拥塞时丢弃最旧指令防止滞后积压；
 *   - 不关心、不包含任何具体业务协议（帧头/帧尾/长度/拆包）。
 */

#ifndef IO__SERIAL__SOCKETSERIAL_HPP
#define IO__SERIAL__SOCKETSERIAL_HPP

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "io/serial/serial_port.hpp"
#include "tools/logger.hpp"

namespace io
{

class SerialPortMultithread
{
public:
  static constexpr std::size_t kMaxWriteQueueSize = 4;

  SerialPortMultithread(
    const std::string & port, int baudrate,
    std::function<void(const std::vector<std::uint8_t> &)> rx_handler)
  : port_(port),
    baudrate_(baudrate),
    quit_(false),
    connected_(false),
    rx_handler_(std::move(rx_handler))
  {
    try_connect();

    read_thread_ = std::thread(&SerialPortMultithread::read_loop, this);
    write_thread_ = std::thread(&SerialPortMultithread::write_loop, this);

    tools::logger()->info("SerialPortMultithread initialized on {}", port_);
  }

  ~SerialPortMultithread()
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      quit_ = true;
    }
    write_cv_.notify_one();

    if (read_thread_.joinable()) read_thread_.join();
    if (write_thread_.joinable()) write_thread_.join();

    serial_port_.Close();
    tools::logger()->info("SerialPortMultithread destroyed");
  }

  void write(const std::vector<std::uint8_t> & data)
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (!connected_.load() || quit_.load()) return;
      // 限制写队列长度，发送拥塞时丢弃最旧控制帧，避免积压过期指令
      while (write_queue_.size() >= kMaxWriteQueueSize) {
        write_queue_.pop_front();
      }
      write_queue_.push_back(data);
    }
    write_cv_.notify_one();
  }

  struct Statistics
  {
    std::size_t chunks_received = 0;  // 串口原始接收块计数（非协议帧数）
    std::size_t bytes_received = 0;
    std::size_t frames_sent = 0;
    std::size_t read_errors = 0;
    std::size_t write_errors = 0;
  };

  Statistics get_stats() const
  {
    std::lock_guard<std::mutex> lock(stats_mutex_);
    return stats_;
  }

  // Host connection epoch, not an MCU sample sequence or device timestamp.
  std::uint64_t connection_generation() const { return connection_generation_.load(); }

private:
  std::string port_;
  int baudrate_;
  std::atomic<bool> quit_;
  std::atomic<bool> connected_;
  std::atomic<std::uint64_t> connection_generation_{0};

  SerialPort serial_port_;

  std::thread read_thread_;
  std::thread write_thread_;

  // 运行期间只有读线程会重开串口。写线程和重连互斥，正常收发可以并行。
  std::mutex port_mutex_;
  std::mutex queue_mutex_;
  std::condition_variable write_cv_;
  std::deque<std::vector<std::uint8_t>> write_queue_;

  mutable std::mutex stats_mutex_;
  Statistics stats_;

  std::function<void(const std::vector<std::uint8_t> &)> rx_handler_;

  void read_loop()
  {
    while (!quit_) {
      if (!connected_.load()) {
        try_reconnect();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }

      try {
        const auto available = serial_port_.GetNumberOfBytesAvailable();
        if (available > 0) {
          std::vector<std::uint8_t> data;
          serial_port_.Read(data, available, 10);  // Preserve partial data on timeout.

          if (!data.empty()) {
            {
              std::lock_guard<std::mutex> lock(stats_mutex_);
              stats_.chunks_received++;
              stats_.bytes_received += data.size();
              stats_.read_errors = 0;
            }
            if (rx_handler_) rx_handler_(data);
          }
        } else {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      } catch (const std::exception & e) {
        tools::logger()->warn("Serial read error: {}", e.what());
        {
          std::lock_guard<std::mutex> lock(stats_mutex_);
          stats_.read_errors++;
        }
        connected_ = false;
      }
    }
  }

  void write_loop()
  {
    while (!quit_) {
      std::vector<std::uint8_t> data_to_send;
      std::uint64_t send_generation = 0;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        write_cv_.wait(lock, [this]() { return quit_ || !write_queue_.empty(); });
        if (quit_) break;

        data_to_send = std::move(write_queue_.front());
        write_queue_.pop_front();
        send_generation = connection_generation_.load();
      }

      if (!data_to_send.empty()) send_data(data_to_send, send_generation);
    }
  }

  void send_data(const std::vector<std::uint8_t> & data, std::uint64_t generation)
  {
    std::lock_guard<std::mutex> lock(port_mutex_);
    if (quit_ || !connected_ || generation != connection_generation_.load()) return;

    try {
      serial_port_.Write(data);
      serial_port_.DrainWriteBuffer();

      std::lock_guard<std::mutex> stats_lock(stats_mutex_);
      stats_.frames_sent++;
    } catch (const std::exception & e) {
      connected_ = false;
      tools::logger()->error("Write failed: {}", e.what());
      std::lock_guard<std::mutex> stats_lock(stats_mutex_);
      stats_.write_errors++;
    }
  }

  void try_connect()
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      write_queue_.clear();
    }

    std::lock_guard<std::mutex> lock(port_mutex_);
    serial_port_.Close();

    try {
      serial_port_.Open(port_, baudrate_);

      ++connection_generation_;
      connected_ = true;
      {
        std::lock_guard<std::mutex> stats_lock(stats_mutex_);
        stats_ = Statistics{};
      }
      tools::logger()->info("Serial port connected: {} @ {} baud", port_, baudrate_);
    } catch (const std::exception & e) {
      tools::logger()->warn("Failed to connect to {}: {}", port_, e.what());
      connected_ = false;
    }
  }

  void try_reconnect()
  {
    static auto last_attempt = std::chrono::steady_clock::now();
    auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration_cast<std::chrono::milliseconds>(now - last_attempt).count() < 2000)
      return;
    last_attempt = now;
    try_connect();
  }
};

}  // namespace io

#endif  // IO__SERIAL__SOCKETSERIAL_HPP
