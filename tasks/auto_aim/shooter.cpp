#include "shooter.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>

#include "tools/math_tools.hpp"

namespace auto_aim
{
Shooter::Shooter(const std::string & config_path) : last_command_{false, false, 0, 0}
{
  const auto yaml = YAML::LoadFile(config_path);
  first_tolerance_ = yaml["first_tolerance"].as<double>() / 57.3;
  second_tolerance_ = yaml["second_tolerance"].as<double>() / 57.3;
  judge_distance_ = yaml["judge_distance"].as<double>();
  auto_fire_ = yaml["auto_fire"].as<bool>();
}

bool Shooter::shoot(
  const io::Command & command, const Aimer & aimer, const std::list<Target> & targets,
  const Eigen::Vector3d & gimbal_pos)
{
  diagnostics_ = {};
  if (!command.control || targets.empty() || !auto_fire_ || !aimer.debug_aim_point.valid) {
    diagnostics_.reason = "disabled_or_invalid_plan";
    last_command_ = command;
    return false;
  }

  const auto target = targets.front();
  const auto state = target.state();
  const double distance = std::hypot(state.x, state.y);
  const double rotation_speed = state.rotation_speed;
  const double abs_omega = std::abs(rotation_speed);
  diagnostics_.plate_id = aimer.debug_aim_point.armor_id;
  diagnostics_.rotation_speed = rotation_speed;
  diagnostics_.distance = distance;
  diagnostics_.judge_distance = judge_distance_;

  // 1. 按目标距离选择基础容差。
  double tolerance = distance > judge_distance_ ? second_tolerance_ : first_tolerance_;

  // 2. 旋转目标放大容差，最多两倍。
  if (abs_omega > 1.5) {
    const double multiplier = std::min(1.0 + 0.4 * (abs_omega - 1.5), 2.0);
    tolerance *= multiplier;
  }

  // 3. 只检查 yaw：当前姿态与当前预测指令之间的最短角误差。
  diagnostics_.yaw_error = std::abs(tools::limit_rad(gimbal_pos[0] - command.yaw));

  // 4. 相邻两帧预测指令的角变化，用于识别换板或目标切换造成的跳变。
  diagnostics_.command_diff = std::abs(tools::limit_rad(last_command_.yaw - command.yaw));
  constexpr double max_plate_switch_jump = 18.0 / 57.3;
  diagnostics_.yaw_window = tolerance;
  diagnostics_.command_jump_limit = abs_omega > 1.5 ? max_plate_switch_jump : tolerance * 2.0;

  const bool normal_shoot =
    diagnostics_.command_diff < tolerance * 2.0 && diagnostics_.yaw_error < tolerance;
  const bool spin_shoot = abs_omega > 1.5 && diagnostics_.command_diff < max_plate_switch_jump &&
                          diagnostics_.yaw_error < tolerance;

  const bool should_shoot = normal_shoot || spin_shoot;
  if (should_shoot) {
    diagnostics_.reason = "allowed";
  } else if (diagnostics_.yaw_error >= tolerance) {
    diagnostics_.reason = "yaw_error";
  } else {
    diagnostics_.reason = "command_jump";
  }
  last_command_ = command;
  return should_shoot;
}
}  // namespace auto_aim
