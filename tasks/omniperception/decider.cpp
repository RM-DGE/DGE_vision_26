#include "decider.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace omniperception
{
Decider::Decider(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  fov_h_ = yaml["fov_h"].as<double>();
  fov_v_ = yaml["fov_v"].as<double>();
  left_camera_yaw_ = yaml["left_camera_yaw_deg"].as<double>();
  right_camera_yaw_ = yaml["right_camera_yaw_deg"].as<double>();
  enemy_color_ = yaml["enemy_color"].as<std::string>() == "red" ? auto_aim::red : auto_aim::blue;

  using P = auto_aim::ArmorPriority;
  // 按 ArmorName 中一至五号和哨兵的顺序排列。
  if (yaml["mode"].as<int>() == 1)
    priorities_ = {P::second, P::forth, P::first, P::first, P::third, P::third};
  else
    priorities_ = {P::second, P::first, P::second, P::second, P::second, P::third};
}

void Decider::prepare(std::list<auto_aim::Armor> & armors) const
{
  armors.remove_if([&](const auto_aim::Armor & a) {
    return a.color != enemy_color_ || a.name == auto_aim::five || !a.four_plate() ||
           !a.valid_corners() ||
           std::find(invincible_armor_.begin(), invincible_armor_.end(), a.name) !=
             invincible_armor_.end();
  });
  for (auto & armor : armors) armor.priority = priorities_[armor.name];
}

void Decider::prepare_omni(DetectionResult & frame, Camera camera) const
{
  prepare(frame.armors);
  if (frame.armors.empty()) return;
  frame.armors.sort([](const auto & a, const auto & b) { return a.priority < b.priority; });

  const auto center = frame.armors.front().center_norm;
  const double yaw = camera == Camera::left    ? left_camera_yaw_
                     : camera == Camera::right ? right_camera_yaw_
                                               : 170.;
  const double h = camera == Camera::back ? 54.2 : fov_h_;
  const double v = camera == Camera::back ? 44.5 : fov_v_;
  frame.delta_yaw = (yaw + (.5 - center.x) * h) * CV_PI / 180;
  frame.delta_pitch = (center.y - .5) * v * CV_PI / 180;
}

io::Command Decider::decide(const std::vector<DetectionResult> & queue) const
{
  if (queue.empty()) return {false, false, 0, 0};
  return {true, false, queue.front().delta_yaw, queue.front().delta_pitch};
}

io::Command Decider::decide(
  DetectionResult & frame, Camera camera, const Eigen::Vector3d & gimbal_pos) const
{
  prepare_omni(frame, camera);
  if (frame.armors.empty()) return {false, false, 0, 0};
  return {true, false, tools::limit_rad(gimbal_pos[0] + frame.delta_yaw), frame.delta_pitch};
}

io::Command Decider::decide(
  auto_aim::YOLO & yolo, const Eigen::Vector3d & gimbal_pos, io::USBCamera & left,
  io::USBCamera & right, io::Camera & back)
{
  const auto camera = static_cast<Camera>(count_);
  count_ = (count_ + 1) % 3;
  if (camera == Camera::back) return decide(yolo, gimbal_pos, back);

  cv::Mat image;
  DetectionResult frame;
  (camera == Camera::left ? left : right).read(image, frame.timestamp);
  frame.armors = yolo.detect(image);
  return decide(frame, camera, gimbal_pos);
}

io::Command Decider::decide(
  auto_aim::YOLO & yolo, const Eigen::Vector3d & gimbal_pos, io::Camera & back) const
{
  cv::Mat image;
  DetectionResult frame;
  back.read(image, frame.timestamp);
  frame.armors = yolo.detect(image);
  return decide(frame, Camera::back, gimbal_pos);
}

// 裁判系统/导航发来的 id 是 1-based，转成 ArmorName 时需要减 1
void Decider::get_invincible_armor(const std::vector<int8_t> & invincible_enemy_ids)
{
  invincible_armor_.clear();

  if (invincible_enemy_ids.empty()) return;

  for (const auto & id : invincible_enemy_ids) {
    tools::logger()->info("invincible armor id: {}", id);
    invincible_armor_.push_back(auto_aim::ArmorName(id - 1));
  }
}

// 只保留导航指定要打的目标编号；输入同样使用 1-based 编码
void Decider::get_auto_aim_target(
  std::list<auto_aim::Armor> & armors, const std::vector<int8_t> & auto_aim_target)
{
  if (auto_aim_target.empty()) return;

  std::vector<auto_aim::ArmorName> auto_aim_targets;

  for (const auto & target : auto_aim_target) {
    if (target <= 0 || static_cast<size_t>(target) > auto_aim::ARMOR_NAMES.size()) {
      tools::logger()->warn("Received invalid auto_aim target value: {}", int(target));
      continue;
    }
    auto_aim_targets.push_back(static_cast<auto_aim::ArmorName>(target - 1));
    tools::logger()->info("nav send auto_aim target is {}", auto_aim::ARMOR_NAMES[target - 1]);
  }

  if (auto_aim_targets.empty()) return;

  armors.remove_if([&](const auto_aim::Armor & a) {
    return std::find(auto_aim_targets.begin(), auto_aim_targets.end(), a.name) ==
           auto_aim_targets.end();
  });
}

}  // namespace omniperception
