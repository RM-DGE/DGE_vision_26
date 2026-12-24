#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <yaml-cpp/yaml.h>
#include <stdexcept>

#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/yolos/yolo11.hpp"
#include "tasks/auto_aim/yolos/yolov8.hpp"
#include "tasks/auto_aim/yolos/yolov5.hpp"
#include "tasks/omniperception/decider.hpp"

namespace
{
void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

void check(const auto_aim::Armor & armor)
{
  const std::vector<cv::Point2f> expected{{200, 120}, {280, 120}, {280, 150}, {200, 150}};
  require(armor.valid_corners(), "valid clockwise corners");
  require(armor.color == auto_aim::red && armor.name == auto_aim::three, "red three");
  for (int i = 0; i < 4; ++i)
    require(cv::norm(armor.points[i] - expected[i]) < .001, "full image point order");
  require(cv::norm(armor.center - cv::Point2f(240, 135)) < .001, "refined pixel center");
  require(cv::norm(armor.center_norm - cv::Point2f(.375, .375)) < .0001, "normalized center");
}

void run(const std::string & config)
{
  cv::Mat image = cv::Mat::zeros(360, 640, CV_8UC3);
  for (int x : {200, 280})
    cv::rectangle(
      image, cv::Point(x - 2, 120), cv::Point(x + 2, 150), cv::Scalar::all(255), cv::FILLED);

  // YOLOv5 的四点依次是左上、左下、右下、右上。人为偏移 2 px 检验精修。
  auto_aim::YOLOV5 v5("configs/sentry.yaml", false);
  cv::Mat output = cv::Mat::zeros(1, 22, CV_32F);
  const float points[] = {101, 60, 101, 75, 141, 75, 141, 60};
  std::copy_n(points, 8, output.ptr<float>());
  output.at<float>(0, 8) = 5;
  output.at<float>(0, 10) = 1;
  output.at<float>(0, 16) = 1;
  const auto detections = v5.postprocess(.5, output, image, 0);
  require(detections.size() == 1, "expected a refined plate");
  check(detections.front());

  auto_aim::YOLO11 yolo11("configs/standard3.yaml", false);
  cv::Mat unordered = cv::Mat::zeros(50, 1, CV_32F);
  const float box[] = {120, 67.5, 40, 15};
  const float corners[] = {140, 75, 100, 60, 100, 75, 140, 60};
  std::copy_n(box, 4, unordered.ptr<float>());
  unordered.at<float>(14, 0) = .95;
  std::copy_n(corners, 8, unordered.ptr<float>() + 42);
  const auto sorted = yolo11.postprocess(.5, unordered, image, 0);
  require(sorted.size() == 1, "expected a sorted plate");
  check(sorted.front());

  auto yaml = YAML::LoadFile("configs/sentry.yaml");
  yaml["use_roi"] = true;
  yaml["roi"]["x"] = 100;
  yaml["roi"]["y"] = 60;
  yaml["roi"]["width"] = -1;
  yaml["roi"]["height"] = -1;
  yaml["yolo_name"] = "yolov8";
  std::ofstream(config) << yaml;
  auto_aim::YOLOV5 cropped(config, false);
  auto request = cropped.start(image);
  require(std::abs(request.scale - 640. / 540) < 1e-6, "ROI scale");
  cropped.finish(request, image, 0);
  for (int i = 0; i < 8; ++i) output.at<float>(0, i) -= i % 2 ? 30 : 50;
  const auto restored = cropped.postprocess(.5, output, image, 0);
  require(restored.size() == 1, "ROI detection");
  check(restored.front());
  require(restored.front().box.tl() == cv::Point(202, 120), "full image box");

  auto_aim::YOLOV8 v8(config, false);
  auto small = v8.start(image);
  require(std::abs(small.scale - 416. / 540) < 1e-6, "v8 input size");
  const auto sync = v8.finish(small, image, 0);
  auto_aim::multithread::MultiThreadDetector async(config);
  const auto t = std::chrono::steady_clock::now();
  auto frame = image.clone();
  async.push(frame, t);
  frame.setTo(0);
  async.push(frame, t + std::chrono::milliseconds(10));
  const auto [original_frame, plates, timestamp] = async.debug_pop();
  require(timestamp == t && cv::norm(original_frame, image) == 0, "frame ownership");
  require(plates.size() == sync.size(), "v8 synchronous and asynchronous count");
  require(std::get<1>(async.pop()) == t + std::chrono::milliseconds(10), "queue order");

  auto_aim::Classifier classifier(config);
  auto plate = restored.front();
  classifier.classify(plate, image);
  require(!plate.pattern.empty() && plate.confidence > 0, "classifier inference");

  // 同一帧中，友方和低优先级装甲板都排在目标前面。
  omniperception::Decider decider("configs/sentry.yaml");
  auto first = detections.front();
  first.color = auto_aim::blue;
  first.center_norm.x = .75f;
  auto low = first;
  low.color = auto_aim::red;
  low.name = auto_aim::sentry;
  omniperception::DetectionResult selected{{first, low, detections.front()}, {}};
  decider.prepare_omni(selected, omniperception::Camera::left);
  require(
    selected.armors.size() == 2 && selected.armors.front().name == auto_aim::three,
    "side camera must select the enemy with the highest priority");
  require(
    std::abs(selected.delta_yaw - (120 + .125 * 87.7) * CV_PI / 180) < 1e-6,
    "side camera angle must belong to the selected armor");

  omniperception::DetectionResult right{{first, detections.front()}, {}};
  decider.prepare_omni(right, omniperception::Camera::right);
  require(
    std::abs(right.delta_yaw - (-120 + .125 * 87.7) * CV_PI / 180) < 1e-6 &&
      std::abs(right.delta_pitch + .125 * 56.7 * CV_PI / 180) < 1e-6,
    "right camera angles use the same selected center and radians");
  omniperception::DetectionResult empty{{first}, {}};
  decider.prepare_omni(empty, omniperception::Camera::left);
  require(empty.armors.empty(), "friendly-only frames do not enter the candidate queue");

  // 两侧都选中左侧灯条时，不能把原始四点改成两点。
  auto_aim::LightbarDetector detector("configs/sentry.yaml");
  auto_aim::Armor narrow(10, 1.f, {}, {{198, 120}, {202, 120}, {202, 150}, {198, 150}});
  const auto original = narrow.points;
  detector.refine(narrow, image);
  require(narrow.points == original, "refinement must keep two distinct bars");
}
}  // namespace

int main(int, char ** argv)
{
  try {
    run((std::filesystem::path(argv[0]).parent_path() / "observation_test.yaml").string());
    std::cout << "Armor observation checks passed\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
