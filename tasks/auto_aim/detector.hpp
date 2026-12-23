#ifndef AUTO_AIM__DETECTOR_HPP
#define AUTO_AIM__DETECTOR_HPP

#include <list>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "armor.hpp"
#include "classifier.hpp"

namespace auto_aim
{

class LightbarDetector
{
public:
  explicit LightbarDetector(const std::string & config_path, bool debug = false);
  std::vector<Lightbar> detect(const cv::Mat & image, const cv::Rect & roi) const;
  void refine(Armor & armor, const cv::Mat & image) const;

private:
  double threshold_, max_angle_error_;
  double min_ratio_, max_ratio_, min_length_;
  bool debug_;
};

class Detector
{
public:
  Detector(const std::string & config_path, bool debug = true);
  std::list<Armor> detect(const cv::Mat & bgr_img, int frame_count = -1);

private:
  LightbarDetector lightbars_;
  Classifier classifier_;
  double min_armor_ratio_, max_armor_ratio_;
  double max_side_ratio_, min_confidence_, max_rectangular_error_;
  bool debug_;

  bool check_geometry(const Armor & armor) const;
  void show_result(
    const cv::Mat & bgr_img, const std::vector<Lightbar> & lightbars,
    const std::list<Armor> & armors, int frame_count) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__DETECTOR_HPP
