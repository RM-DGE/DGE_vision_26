#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <list>
#include <memory>
#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <string>

#include "armor.hpp"

namespace auto_aim
{
class YOLOBase
{
public:
  virtual ~YOLOBase() = default;

  using Mode = ov::hint::PerformanceMode;
  struct Request
  {
    ov::InferRequest infer;
    double scale;
  };

  std::list<Armor> detect(const cv::Mat & img, int frame_count);
  Request start(const cv::Mat & img);
  std::list<Armor> finish(Request & request, const cv::Mat & img, int frame_count);

  virtual std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count) = 0;

protected:
  YOLOBase(const std::string & config_path, const char * model_key, bool debug, Mode mode);
  cv::Rect region(cv::Size size) const;
  bool debug_, use_roi_;
  double min_confidence_;
  cv::Rect roi_;
  static constexpr float nms_threshold_ = 0.3f;
  static constexpr float score_threshold_ = 0.7f;

private:
  ov::CompiledModel model_;
};

std::unique_ptr<YOLOBase> make_yolo(
  const std::string & config_path, bool debug, YOLOBase::Mode mode);

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true);

  std::list<Armor> detect(const cv::Mat & img, int frame_count = -1);

  std::list<Armor> postprocess(
    double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count);

private:
  std::unique_ptr<YOLOBase> yolo_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP
