#include "perceptron.hpp"

#include <algorithm>

#include "tools/logger.hpp"

namespace omniperception
{
Perceptron::Perceptron(
  io::USBCamera & left, io::USBCamera & right, const Decider & decider,
  const std::string & config_path, bool debug)
: decider_(decider),
  detectors_{auto_aim::YOLO(config_path, false), auto_aim::YOLO(config_path, false)},
  debug_(debug)
{
  threads_[0] = std::thread([this, &left] { parallel_infer(left, Camera::left); });
  threads_[1] = std::thread([this, &right] { parallel_infer(right, Camera::right); });
}

Perceptron::~Perceptron()
{
  stop_ = true;
  for (auto & thread : threads_) thread.join();
}

std::vector<DetectionResult> Perceptron::get_detection_queue()
{
  std::vector<DetectionResult> result;
  while (!detection_queue_.empty()) result.push_back(detection_queue_.pop());
  std::stable_sort(result.begin(), result.end(), [](const auto & a, const auto & b) {
    return a.armors.front().priority < b.armors.front().priority;
  });
  return result;
}

std::array<DebugFrame, 2> Perceptron::get_debug_frames() const
{
  std::lock_guard<std::mutex> lock(debug_mutex_);
  return debug_frames_;
}

void Perceptron::parallel_infer(io::USBCamera & camera, Camera side)
{
  const int index = side == Camera::left ? 0 : 1;
  try {
    while (!stop_) {
      cv::Mat image;
      DetectionResult frame;
      camera.read(image, frame.timestamp);
      if (image.empty()) continue;
      frame.armors = detectors_[index].detect(image);
      decider_.prepare_omni(frame, side);
      if (debug_) {
        std::lock_guard<std::mutex> lock(debug_mutex_);
        debug_frames_[index] = {image, frame.armors, frame.delta_yaw};
      }
      if (!frame.armors.empty()) detection_queue_.push(frame);
    }
  } catch (const std::exception & e) {
    tools::logger()->error("USB camera {}: {}", index, e.what());
  }
}
}  // namespace omniperception
