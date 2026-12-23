#include "mt_detector.hpp"

namespace auto_aim::multithread
{
MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool debug)
: yolo_(make_yolo(config_path, debug, YOLOBase::Mode::THROUGHPUT))
{
}

void MultiThreadDetector::push(cv::Mat img, std::chrono::steady_clock::time_point t)
{
  queue_.push({img.clone(), t, yolo_->start(img)});
}

std::tuple<std::list<Armor>, std::chrono::steady_clock::time_point> MultiThreadDetector::pop()
{
  auto [img, armors, t] = debug_pop();
  return {std::move(armors), t};
}

std::tuple<cv::Mat, std::list<Armor>, std::chrono::steady_clock::time_point>
MultiThreadDetector::debug_pop()
{
  auto [img, t, request] = queue_.pop();
  auto armors = yolo_->finish(request, img, 0);
  return {std::move(img), std::move(armors), t};
}

}  // namespace auto_aim::multithread
