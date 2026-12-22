#include "armor.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace auto_aim
{
// YOLOv8 和 YOLO11 输出无序角点，在检测端统一为左上、右上、右下、左下。
void sort_keypoints(std::vector<cv::Point2f> & points)
{
  std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) { return a.y < b.y; });
  if (points[0].x > points[1].x) std::swap(points[0], points[1]);
  if (points[2].x < points[3].x) std::swap(points[2], points[3]);
}

Lightbar::Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id)
: id(id), rotated_rect(rotated_rect)
{
  std::vector<cv::Point2f> corners(4);
  rotated_rect.points(&corners[0]);
  std::sort(corners.begin(), corners.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.y < b.y;
  });

  center = rotated_rect.center;
  top = (corners[0] + corners[1]) / 2;
  bottom = (corners[2] + corners[3]) / 2;
  top2bottom = bottom - top;

  points.emplace_back(top);
  points.emplace_back(bottom);

  width = cv::norm(corners[0] - corners[1]);
  angle = std::atan2(top2bottom.y, top2bottom.x);
  angle_error = std::abs(angle - CV_PI / 2);
  length = cv::norm(top2bottom);
  ratio = length / width;
}

// 传统灯条配对
Armor::Armor(const Lightbar & left, const Lightbar & right)
: left(left), right(right), duplicated(false)
{
  color = left.color;
  center = (left.center + right.center) / 2;

  points.emplace_back(left.top);
  points.emplace_back(right.top);
  points.emplace_back(right.bottom);
  points.emplace_back(left.bottom);

  auto left2right = right.center - left.center;
  auto width = cv::norm(left2right);
  auto max_lightbar_length = std::max(left.length, right.length);
  auto min_lightbar_length = std::min(left.length, right.length);
  ratio = width / max_lightbar_length;
  side_ratio = max_lightbar_length / min_lightbar_length;

  auto roll = std::atan2(left2right.y, left2right.x);
  auto left_rectangular_error = std::abs(left.angle - roll - CV_PI / 2);
  auto right_rectangular_error = std::abs(right.angle - roll - CV_PI / 2);
  rectangular_error = std::max(left_rectangular_error, right_rectangular_error);
}

Armor::Armor(
  int class_id, float confidence, const cv::Rect & box, std::vector<cv::Point2f> points,
  cv::Point2f offset)
: points(std::move(points)), class_id(class_id), box(box), confidence(confidence)
{
  if (class_id >= 0 && class_id < static_cast<int>(armor_properties.size()))
    std::tie(color, name, type) = armor_properties[class_id];
  this->box += cv::Point(offset);
  for (auto & point : this->points) point += offset;
  update_geometry();
}

Armor::Armor(
  int color_id, int num_id, float confidence, const cv::Rect & box, std::vector<cv::Point2f> points,
  cv::Point2f offset)
: Armor(-1, confidence, box, std::move(points), offset)
{
  color = color_id == 0 ? blue : color_id == 1 ? red : extinguish;
  name = num_id == 0 ? sentry : num_id > 5 ? ArmorName(num_id) : ArmorName(num_id - 1);
  type = num_id == 1 ? big : small;
}

void Armor::update_geometry()
{
  if (points.size() != 4) return;
  center = (points[0] + points[1] + points[2] + points[3]) * .25f;
  const auto l = points[3] - points[0];
  const auto r = points[2] - points[1];
  const auto d = points[1] + points[2] - points[0] - points[3];
  const double roll = std::atan2(d.y, d.x);
  const double left_length = cv::norm(l), right_length = cv::norm(r);
  const double shorter = std::min(left_length, right_length);
  if (shorter < 1) {
    ratio = side_ratio = rectangular_error = 0;
    return;
  }
  const double length = std::max(left_length, right_length);
  ratio = std::max(cv::norm(points[1] - points[0]), cv::norm(points[2] - points[3])) / length;
  side_ratio = length / shorter;
  rectangular_error = std::max(
    std::abs(std::atan2(l.y, l.x) - roll - CV_PI / 2),
    std::abs(std::atan2(r.y, r.x) - roll - CV_PI / 2));
}

void Armor::set_center_norm(cv::Size size)
{
  center_norm = {center.x / size.width, center.y / size.height};
}

bool Armor::valid_corners() const
{
  if (points.size() != 4 || points[0].y >= points[3].y || points[1].y >= points[2].y) return false;
  // 图像坐标系依次为左上、右上、右下、左下
  for (int i = 0; i < 4; ++i) {
    const auto a = points[(i + 1) % 4] - points[i];
    const auto b = points[(i + 2) % 4] - points[(i + 1) % 4];
    const double cross = a.cross(b);
    if (!std::isfinite(cross) || cross <= 0 || a.dot(a) < 1) return false;
  }
  return true;
}

bool Armor::valid_type() const
{
  if (type == small) return name != base;
  return name != two && name != sentry && name != outpost;
}

bool Armor::four_plate() const { return name >= one && name <= sentry && type == small; }

}  // namespace auto_aim
