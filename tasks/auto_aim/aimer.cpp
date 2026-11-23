#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
Aimer::Aimer(const std::string & config_path) : fire_control_(load_fire_control_config(config_path))
{
  const auto yaml = YAML::LoadFile(config_path);
  yaw_offset_ = yaml["yaw_offset"].as<double>() / 57.3;
  pitch_offset_ = yaml["pitch_offset"].as<double>() / 57.3;
  high_speed_delay_time_ = yaml["high_speed_delay_time"].as<double>();
  low_speed_delay_time_ = yaml["low_speed_delay_time"].as<double>();
  decision_speed_ = yaml["decision_speed"].as<double>();
  for (double v : {high_speed_delay_time_, low_speed_delay_time_, decision_speed_})
    if (!std::isfinite(v) || v < 0.0) throw std::invalid_argument("Invalid aim delay or speed");
  if (!std::isfinite(yaw_offset_) || !std::isfinite(pitch_offset_))
    throw std::invalid_argument("Invalid aim offset");
}

void Aimer::reset()
{
  fire_control_.reset();
  plan_ = {};
  debug_aim_point = {};
}

std::optional<FireCandidate> Aimer::solve_point(
  const Target & base, const FireSelection & selection, int armor_id, double delay,
  double bullet_speed) const
{
  const auto state = base.state();
  double fly_time = std::hypot(state.x, state.y) / bullet_speed;
  for (int iter = 0; iter < 10; ++iter) {
    const double hit_dt = delay + fly_time;
    const auto future = base.at(hit_dt);
    const auto plates = future.xyza_list();
    Eigen::Vector4d point;
    if (armor_id >= 0) {
      if (!fire_plate_eligible(future, armor_id)) return std::nullopt;
      point = plates[armor_id];
    } else {
      if (!fire_plate_eligible(future, selection.reference_plate)) return std::nullopt;
      const auto center = future.state();
      const auto & reference = plates[selection.reference_plate];
      const double radius = std::hypot(reference.x() - center.x, reference.y() - center.y);
      const double angle = std::atan2(center.y, center.x) +
                           (selection.mode == FireMode::boundary ? selection.boundary_offset : 0.0);
      // 中心模式保持中心方位，使用所选高度组的前侧轨道距离和板高度。
      point = {
        center.x - radius * std::cos(angle), center.y - radius * std::sin(angle), reference.z(),
        angle};
    }
    if (!point.allFinite()) return std::nullopt;
    const double distance = std::hypot(point.x(), point.y());
    if (distance < 0.01) return std::nullopt;
    const tools::Trajectory trajectory(bullet_speed, distance, point.z());
    if (
      trajectory.unsolvable || !std::isfinite(trajectory.fly_time) ||
      !std::isfinite(trajectory.pitch))
      return std::nullopt;
    if (std::abs(trajectory.fly_time - fly_time) < 0.001) {
      return FireCandidate{
        {true, point, armor_id},
        std::atan2(point.y(), point.x()) + yaw_offset_,
        -(trajectory.pitch + pitch_offset_),
        hit_dt};
    }
    fly_time = trajectory.fly_time;
  }
  return std::nullopt;
}

io::Command Aimer::aim(
  std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
  bool to_now)
{
  plan_ = {};
  debug_aim_point = {};
  if (targets.empty() || !targets.front().checkinit()) {
    reset();
    return {false, false, 0.0, 0.0};
  }
  const auto & base = targets.front();
  const auto state = base.state();
  if (!std::isfinite(bullet_speed) || !std::isfinite(state.rotation_speed))
    return {false, false, 0.0, 0.0};
  if (bullet_speed < 14.0) bullet_speed = 23.0;
  const auto now = to_now ? std::chrono::steady_clock::now() : timestamp;
  const double process_time = to_now ? tools::delta_time(now, base.time()) : 0.005;
  const double delay =
    process_time + (std::abs(state.rotation_speed) > decision_speed_ ? high_speed_delay_time_
                                                                     : low_speed_delay_time_);
  if (!std::isfinite(delay) || process_time < 0.0) return {false, false, 0.0, 0.0};
  const double seed_flight = std::hypot(state.x, state.y) / bullet_speed;
  if (!std::isfinite(seed_flight)) return {false, false, 0.0, 0.0};

  // 每帧只更新一次模式和锁板，飞行时间迭代期间固定选择。
  const auto selection = fire_control_.select(base.at(delay + seed_flight), now);
  plan_.decision_time = now;
  plan_.mode = selection.mode;
  plan_.half_window = selection.half_window;
  plan_.enter_window = selection.enter_window;
  plan_.locked_plate = selection.plate_id;
  plan_.height_group = selection.reference_plate >= 0 ? selection.reference_plate % 2 : -1;
  plan_.reason = selection.reason;
  if (!selection.valid) return {false, false, 0.0, 0.0};
  const int control_id = selection.mode == FireMode::track ? selection.plate_id : -1;
  const auto control = solve_point(base, selection, control_id, delay, bullet_speed);
  if (!control) {
    plan_.reason = "control_ballistic_failure";
    return {false, false, 0.0, 0.0};
  }
  if (
    selection.mode == FireMode::track &&
    std::abs(fire_plate_angle(base.at(control->hit_dt), control->armor.xyza)) >
      selection.half_window) {
    fire_control_.release_plate();
    plan_.reason = "plate_left_during_solution";
    return {false, false, 0.0, 0.0};
  }
  plan_.valid = true;
  plan_.control_point = control->armor;
  plan_.control_hit_dt = control->hit_dt;
  debug_aim_point = plan_.control_point;
  for (int id = 0; id < 4; ++id) {
    if (selection.mode == FireMode::track && id != selection.plate_id) continue;
    if (selection.mode == FireMode::center && id % 2 != plan_.height_group) continue;
    const auto candidate =
      id == control_id ? control : solve_point(base, selection, id, delay, bullet_speed);
    if (!candidate) continue;
    const auto & p = candidate->armor.xyza;
    if (std::cos(tools::limit_rad(p.w() - std::atan2(p.y(), p.x()))) <= 1e-6) continue;
    plan_.candidates.push_back(*candidate);
  }
  return {true, false, control->yaw, control->pitch};
}
}  // namespace auto_aim
