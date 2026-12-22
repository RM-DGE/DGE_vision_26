#ifndef AUTO_AIM__ARMOR_HPP
#define AUTO_AIM__ARMOR_HPP

#include <Eigen/Dense>
#include <limits>
#include <opencv2/opencv.hpp>
#include <string>
#include <tuple>
#include <vector>

namespace auto_aim
{
enum Color
{
  red,
  blue,
  extinguish,
  purple
};
const std::vector<std::string> COLORS = {"red", "blue", "extinguish", "purple"};

enum ArmorType
{
  big,
  small
};
const std::vector<std::string> ARMOR_TYPES = {"big", "small"};

enum ArmorName
{
  one,
  two,
  three,
  four,
  five,
  sentry,
  outpost,
  base,
  not_armor
};
const std::vector<std::string> ARMOR_NAMES = {"one",    "two",     "three", "four",     "five",
                                              "sentry", "outpost", "base",  "not_armor"};

enum ArmorPriority
{
  first = 1,
  second,
  third,
  forth,
  fifth
};

// clang-format off
const std::vector<std::tuple<Color, ArmorName, ArmorType>> armor_properties = {
  {blue, sentry, small},     {red, sentry, small},     {extinguish, sentry, small},
  {blue, one, small},        {red, one, small},        {extinguish, one, small},
  {blue, two, small},        {red, two, small},        {extinguish, two, small},
  {blue, three, small},      {red, three, small},      {extinguish, three, small},
  {blue, four, small},       {red, four, small},       {extinguish, four, small},
  {blue, five, small},       {red, five, small},       {extinguish, five, small},
  {blue, outpost, small},    {red, outpost, small},    {extinguish, outpost, small},
  {blue, base, big},         {red, base, big},         {extinguish, base, big},      {purple, base, big},
  {blue, base, small},       {red, base, small},       {extinguish, base, small},    {purple, base, small},
  {blue, three, big},        {red, three, big},        {extinguish, three, big},
  {blue, four, big},         {red, four, big},         {extinguish, four, big},
  {blue, five, big},         {red, five, big},         {extinguish, five, big}};
// clang-format on

void sort_keypoints(std::vector<cv::Point2f> & points);

struct Lightbar
{
  std::size_t id = 0;
  Color color = extinguish;
  cv::Point2f center, top, bottom, top2bottom;
  std::vector<cv::Point2f> points;
  double angle, angle_error, length, width, ratio;
  cv::RotatedRect rotated_rect;

  Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id);
  Lightbar() = default;
};

struct Armor
{
  int observation_id = 0;
  Color color = extinguish;
  Lightbar left, right;
  cv::Point2f center;               // 不是对角线交点，不能作为实际中心！
  cv::Point2f center_norm;          // 归一化坐标
  std::vector<cv::Point2f> points;  // 左上、右上、右下、左下，原图像素坐标

  double ratio = 0;              // 两灯条的中点连线与长灯条的长度之比
  double side_ratio = 0;         // 长灯条与短灯条的长度之比
  double rectangular_error = 0;  // 灯条和中点连线所成夹角与π/2的差值

  ArmorType type = small;
  ArmorName name = not_armor;
  ArmorPriority priority = ArmorPriority::fifth;
  int class_id = -1;
  cv::Rect box;
  cv::Mat pattern;
  double confidence = 0;
  bool duplicated = false;

  Eigen::Vector3d xyz_in_world;  // 单位：m
  Eigen::Vector3d ypr_in_world;  // 单位：rad

  bool pose_valid = false;
  double pose_rms_px = std::numeric_limits<double>::quiet_NaN();
  std::string pose_status = "not_solved";

  Armor(const Lightbar & left, const Lightbar & right);
  Armor(
    int class_id, float confidence, const cv::Rect & box, std::vector<cv::Point2f> points,
    cv::Point2f offset = {});
  Armor(
    int color_id, int num_id, float confidence, const cv::Rect & box,
    std::vector<cv::Point2f> points, cv::Point2f offset = {});

  void update_geometry();
  void set_center_norm(cv::Size size);
  bool valid_corners() const;
  bool valid_type() const;
  bool four_plate() const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__ARMOR_HPP
