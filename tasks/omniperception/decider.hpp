#ifndef OMNIPERCEPTION__DECIDER_HPP
#define OMNIPERCEPTION__DECIDER_HPP

#include <Eigen/Dense>
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "detection.hpp"
#include "io/camera.hpp"
#include "io/command.hpp"
#include "io/usbcamera/usbcamera.hpp"
#include "tasks/auto_aim/yolo.hpp"

namespace omniperception
{
enum class Camera
{
  left,
  right,
  back
};

class Decider
{
public:
  explicit Decider(const std::string & config_path);

  void prepare(std::list<auto_aim::Armor> & armors) const;
  void prepare_omni(DetectionResult & frame, Camera camera) const;

  io::Command decide(const std::vector<DetectionResult> & detection_queue) const;
  io::Command decide(
    auto_aim::YOLO & yolo, const Eigen::Vector3d & gimbal_pos, io::USBCamera & left,
    io::USBCamera & right, io::Camera & back);
  io::Command decide(
    auto_aim::YOLO & yolo, const Eigen::Vector3d & gimbal_pos, io::Camera & back) const;

  void get_invincible_armor(const std::vector<int8_t> & invincible_enemy_ids);
  void get_auto_aim_target(
    std::list<auto_aim::Armor> & armors, const std::vector<int8_t> & auto_aim_target);

private:
  double fov_h_, fov_v_;
  double left_camera_yaw_, right_camera_yaw_;
  int count_ = 0;
  auto_aim::Color enemy_color_;
  std::array<auto_aim::ArmorPriority, 6> priorities_;
  std::vector<auto_aim::ArmorName> invincible_armor_;

  io::Command decide(
    DetectionResult & frame, Camera camera, const Eigen::Vector3d & gimbal_pos) const;
};
}  // namespace omniperception

#endif  // OMNIPERCEPTION__DECIDER_HPP
