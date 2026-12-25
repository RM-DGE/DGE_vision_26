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
  if (!targets.front().tracking) {
    diagnostics_.reason = "not_tracking";
    last_command_ = command;
    return false;
  }

  const auto target = targets.front();
  const auto state = target.state();
  // 用于 judge_distance 远近容差判断的是车心水平距离，不是板心弹道距离。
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
  const double normal_jump_limit = tolerance * 2.0;
  const double spin_jump_limit = abs_omega > 1.5 ? max_plate_switch_jump : 0.0;
  // 普通与旋转分支任一通过即可；旋转模式实际门限是 max(18°, 2×容差)。
  diagnostics_.command_jump_limit = std::max(normal_jump_limit, spin_jump_limit);

  const bool normal_shoot =
    diagnostics_.command_diff < normal_jump_limit && diagnostics_.yaw_error < tolerance;
  const bool spin_shoot = spin_jump_limit > 0.0 && diagnostics_.command_diff < spin_jump_limit &&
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

void Shooter::reset()
{
  last_command_ = io::Command{false, false, 0, 0};
  diagnostics_ = {};
}
}  // namespace auto_aim
