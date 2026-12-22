#ifndef OMNIPERCEPTION__PERCEPTRON_HPP
#define OMNIPERCEPTION__PERCEPTRON_HPP

#include <array>
#include <atomic>
#include <mutex>
#include <thread>

#include "decider.hpp"
#include "tools/thread_safe_queue.hpp"

namespace omniperception
{
struct DebugFrame
{
  cv::Mat img;
  std::list<auto_aim::Armor> armors;
  double delta_yaw = 0;
};

class Perceptron
{
public:
  Perceptron(
    io::USBCamera & left, io::USBCamera & right, const Decider & decider,
    const std::string & config_path, bool debug = false);
  ~Perceptron();

  std::vector<DetectionResult> get_detection_queue();
  std::array<DebugFrame, 2> get_debug_frames() const;

private:
  const Decider & decider_;
  std::array<auto_aim::YOLO, 2> detectors_;
  tools::ThreadSafeQueue<DetectionResult> detection_queue_{10};
  std::atomic<bool> stop_{false};
  bool debug_;
  std::array<DebugFrame, 2> debug_frames_;
  mutable std::mutex debug_mutex_;
  std::array<std::thread, 2> threads_;

  void parallel_infer(io::USBCamera & camera, Camera side);
};
}  // namespace omniperception

#endif  // OMNIPERCEPTION__PERCEPTRON_HPP
