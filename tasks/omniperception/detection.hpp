#ifndef OMNIPERCEPTION__DETECTION_HPP
#define OMNIPERCEPTION__DETECTION_HPP

#include <chrono>
#include <list>

#include "tasks/auto_aim/armor.hpp"

namespace omniperception
{
struct DetectionResult
{
  std::list<auto_aim::Armor> armors;
  std::chrono::steady_clock::time_point timestamp;
  // 同帧第一块装甲板相对云台的偏角，单位 rad。
  double delta_yaw = 0;
  double delta_pitch = 0;
};
}  // namespace omniperception

#endif  // OMNIPERCEPTION__DETECTION_HPP
