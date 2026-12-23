#include "detector.hpp"

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>

#include "tools/img_tools.hpp"

namespace auto_aim
{
LightbarDetector::LightbarDetector(const std::string & config_path, bool debug) : debug_(debug)
{
  const auto yaml = YAML::LoadFile(config_path);
  threshold_ = yaml["threshold"].as<double>();
  max_angle_error_ = yaml["max_angle_error"].as<double>() * CV_PI / 180;
  min_ratio_ = yaml["min_lightbar_ratio"].as<double>();
  max_ratio_ = yaml["max_lightbar_ratio"].as<double>();
  min_length_ = yaml["min_lightbar_length"].as<double>();
}

std::vector<Lightbar> LightbarDetector::detect(const cv::Mat & image, const cv::Rect & roi) const
{
  cv::Mat gray, binary;
  cv::cvtColor(image(roi), gray, cv::COLOR_BGR2GRAY);
  cv::threshold(gray, binary, threshold_, 255, cv::THRESH_BINARY);
  if (debug_) cv::imshow("binary_img", binary);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE, roi.tl());
  std::vector<Lightbar> bars;
  for (const auto & contour : contours) {
    Lightbar bar(cv::minAreaRect(contour), bars.size());
    if (
      bar.angle_error >= max_angle_error_ || bar.length <= min_length_ || bar.ratio <= min_ratio_ ||
      bar.ratio >= max_ratio_)
      continue;
    int color_difference = 0;
    for (const auto & p : contour) {
      const auto & pixel = image.at<cv::Vec3b>(p);
      color_difference += pixel[2] - pixel[0];
    }
    bar.color = color_difference < 0 ? blue : red;
    bars.push_back(std::move(bar));
  }
  return bars;
}

Detector::Detector(const std::string & config_path, bool debug)
: lightbars_(config_path, debug), classifier_(config_path), debug_(debug)
{
  const auto yaml = YAML::LoadFile(config_path);
  min_armor_ratio_ = yaml["min_armor_ratio"].as<double>();
  max_armor_ratio_ = yaml["max_armor_ratio"].as<double>();
  max_side_ratio_ = yaml["max_side_ratio"].as<double>();
  min_confidence_ = yaml["min_confidence"].as<double>();
  max_rectangular_error_ = yaml["max_rectangular_error"].as<double>() * CV_PI / 180;
}

std::list<Armor> Detector::detect(const cv::Mat & bgr_img, int frame_count)
{
  auto lightbars = lightbars_.detect(bgr_img, cv::Rect({}, bgr_img.size()));
  std::sort(lightbars.begin(), lightbars.end(), [](const Lightbar & a, const Lightbar & b) {
    return a.center.x < b.center.x;
  });

  // 获取装甲板
  std::list<Armor> armors;
  for (auto left = lightbars.begin(); left != lightbars.end(); left++) {
    for (auto right = std::next(left); right != lightbars.end(); right++) {
      if (left->color != right->color) continue;

      auto armor = Armor(*left, *right);
      if (!check_geometry(armor)) continue;

      classifier_.classify(armor, bgr_img);
      if (armor.name == not_armor || armor.confidence <= min_confidence_) continue;
      const bool large = armor.name == one || armor.name == base;
      if ((large && armor.ratio < 2.5) || (!large && armor.ratio > 3)) continue;
      armor.type = large ? big : small;
      armor.set_center_norm(bgr_img.size());
      armors.emplace_back(armor);
    }
  }

  // 检查装甲板是否存在共用灯条的情况
  for (auto armor1 = armors.begin(); armor1 != armors.end(); armor1++) {
    for (auto armor2 = std::next(armor1); armor2 != armors.end(); armor2++) {
      if (
        armor1->left.id != armor2->left.id && armor1->left.id != armor2->right.id &&
        armor1->right.id != armor2->left.id && armor1->right.id != armor2->right.id) {
        continue;
      }

      // 装甲板重叠, 保留roi小的
      if (armor1->left.id == armor2->left.id || armor1->right.id == armor2->right.id) {
        auto area1 = armor1->pattern.cols * armor1->pattern.rows;
        auto area2 = armor2->pattern.cols * armor2->pattern.rows;
        if (area1 < area2)
          armor2->duplicated = true;
        else
          armor1->duplicated = true;
      }

      // 装甲板相连，保留置信度大的
      if (armor1->left.id == armor2->right.id || armor1->right.id == armor2->left.id) {
        if (armor1->confidence < armor2->confidence)
          armor1->duplicated = true;
        else
          armor2->duplicated = true;
      }
    }
  }

  armors.remove_if([&](const Armor & a) { return a.duplicated; });

  if (debug_) show_result(bgr_img, lightbars, armors, frame_count);

  return armors;
}

void LightbarDetector::refine(Armor & armor, const cv::Mat & image) const
{
  if (!armor.valid_corners()) return;
  const auto & tl = armor.points[0];
  const auto & tr = armor.points[1];
  const auto & br = armor.points[2];
  const auto & bl = armor.points[3];
  // 各向外留四分之一板宽、二分之一灯条高度，输出仍为原图坐标。
  auto roi = cv::boundingRect(armor.points);
  const cv::Point margin(roi.width / 4, roi.height / 2);
  roi = cv::Rect(roi.tl() - margin, roi.br() + margin) & cv::Rect({}, image.size());
  if (roi.empty()) return;
  const auto bars = detect(image, roi);
  if (bars.size() < 2) return;
  const auto distance = [](const Lightbar & bar, cv::Point2f top, cv::Point2f bottom) {
    return cv::norm(bar.top - top) + cv::norm(bar.bottom - bottom);
  };
  const auto closest = [&](cv::Point2f top, cv::Point2f bottom) {
    return std::min_element(bars.begin(), bars.end(), [&](const auto & a, const auto & b) {
      return distance(a, top, bottom) < distance(b, top, bottom);
    });
  };
  const auto left = closest(tl, bl);
  const auto right = closest(tr, br);
  if (left == right || distance(*left, tl, bl) + distance(*right, tr, br) >= 15) return;
  armor.points = {left->top, right->top, right->bottom, left->bottom};
  armor.update_geometry();
}

bool Detector::check_geometry(const Armor & armor) const
{
  auto ratio_ok = armor.ratio > min_armor_ratio_ && armor.ratio < max_armor_ratio_;
  auto side_ratio_ok = armor.side_ratio < max_side_ratio_;
  auto rectangular_error_ok = armor.rectangular_error < max_rectangular_error_;
  return ratio_ok && side_ratio_ok && rectangular_error_ok;
}

void Detector::show_result(
  const cv::Mat & bgr_img, const std::vector<Lightbar> & lightbars, const std::list<Armor> & armors,
  int frame_count) const
{
  auto detection = bgr_img.clone();
  tools::draw_text(detection, fmt::format("[{}]", frame_count), {10, 30}, {255, 255, 255});

  for (const auto & lightbar : lightbars) {
    auto info = fmt::format(
      "{:.1f} {:.1f} {:.1f} {}", lightbar.angle_error * 57.3, lightbar.ratio, lightbar.length,
      COLORS[lightbar.color]);
    tools::draw_text(detection, info, lightbar.top, {0, 255, 255});
    tools::draw_points(detection, lightbar.points, {0, 255, 255}, 3);
  }

  for (const auto & armor : armors) {
    auto info = fmt::format(
      "{:.2f} {:.2f} {:.1f} {:.2f} {} {}", armor.ratio, armor.side_ratio,
      armor.rectangular_error * 57.3, armor.confidence, ARMOR_NAMES[armor.name],
      ARMOR_TYPES[armor.type]);
    tools::draw_points(detection, armor.points, {0, 255, 0});
    tools::draw_text(detection, info, armor.left.bottom, {0, 255, 0});
  }

  cv::resize(detection, detection, {}, 0.5, 0.5);
  cv::imshow("detection", detection);
}

}  // namespace auto_aim
