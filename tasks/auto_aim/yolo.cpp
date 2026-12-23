#include "yolo.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include "yolos/yolo11.hpp"
#include "yolos/yolov5.hpp"
#include "yolos/yolov8.hpp"

namespace auto_aim
{
YOLOBase::YOLOBase(const std::string & config_path, const char * model_key, bool debug, Mode mode)
: debug_(debug)
{
  const auto yaml = YAML::LoadFile(config_path);
  min_confidence_ = yaml["min_confidence"].as<double>();
  use_roi_ = yaml["use_roi"].as<bool>();
  if (use_roi_) {
    const auto roi = yaml["roi"];
    roi_ = {roi["x"].as<int>(), roi["y"].as<int>(), roi["width"].as<int>(), roi["height"].as<int>()};
  }

  ov::Core core;
  auto model = core.read_model(yaml[model_key].as<std::string>());
  ov::preprocess::PrePostProcessor ppp(model);
  auto & input = ppp.input();
  input.tensor()
    .set_element_type(ov::element::u8)
    .set_layout("NHWC")
    .set_color_format(ov::preprocess::ColorFormat::BGR);
  input.model().set_layout("NCHW");
  input.preprocess()
    .convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB)
    .scale(255.0);
  model_ = core.compile_model(
    ppp.build(), yaml["device"].as<std::string>(), ov::hint::performance_mode(mode));
}

cv::Rect YOLOBase::region(cv::Size size) const
{
  if (!use_roi_) return {{}, size};
  auto roi = roi_;
  if (roi.width == -1) roi.width = size.width - roi.x;
  if (roi.height == -1) roi.height = size.height - roi.y;
  return roi;
}

YOLOBase::Request YOLOBase::start(const cv::Mat & img)
{
  const auto crop = img(region(img.size()));
  auto infer = model_.create_infer_request();
  // 直接写入请求持有的张量，异步推理期间输入始终有效。
  auto tensor = infer.get_input_tensor();
  const auto shape = tensor.get_shape();
  cv::Mat input(shape[1], shape[2], CV_8UC3, tensor.data());
  const double scale = std::min(double(input.cols) / crop.cols, double(input.rows) / crop.rows);
  const cv::Size size(int(crop.cols * scale), int(crop.rows * scale));
  input.setTo(0);
  cv::resize(crop, input(cv::Rect({}, size)), size);
  infer.start_async();
  return {std::move(infer), scale};
}

std::list<Armor> YOLOBase::finish(Request & request, const cv::Mat & img, int frame_count)
{
  request.infer.wait();
  auto tensor = request.infer.get_output_tensor();
  const auto shape = tensor.get_shape();
  cv::Mat output(shape[1], shape[2], CV_32F, tensor.data());
  return postprocess(request.scale, output, img, frame_count);
}

std::list<Armor> YOLOBase::detect(const cv::Mat & img, int frame_count)
{
  if (img.empty()) return {};
  auto request = start(img);
  return finish(request, img, frame_count);
}

std::unique_ptr<YOLOBase> make_yolo(
  const std::string & config_path, bool debug, YOLOBase::Mode mode)
{
  const auto name = YAML::LoadFile(config_path)["yolo_name"].as<std::string>();
  if (name == "yolov5") return std::make_unique<YOLOV5>(config_path, debug, mode);
  if (name == "yolov8") return std::make_unique<YOLOV8>(config_path, debug, mode);
  if (name == "yolo11") return std::make_unique<YOLO11>(config_path, debug, mode);
  throw std::runtime_error("Unknown yolo name: " + name);
}

YOLO::YOLO(const std::string & config_path, bool debug)
: yolo_(make_yolo(config_path, debug, YOLOBase::Mode::LATENCY))
{
}

std::list<Armor> YOLO::detect(const cv::Mat & img, int frame_count)
{
  return yolo_->detect(img, frame_count);
}

std::list<Armor> YOLO::postprocess(
  double scale, cv::Mat & output, const cv::Mat & bgr_img, int frame_count)
{
  return yolo_->postprocess(scale, output, bgr_img, frame_count);
}

}  // namespace auto_aim
