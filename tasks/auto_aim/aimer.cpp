#include "aimer.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <stdexcept>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"

namespace auto_aim
{
Aimer::Aimer(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  coming_angle_ = yaml["comming_angle"].as<double>() / 57.3;
  leaving_angle_ = yaml["leaving_angle"].as<double>() / 57.3;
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

int Aimer::choose_plate(const Target & target)
{
  if (track_id_ != target.track_id) {
    lock_id_ = -1;
    track_id_ = target.track_id;
  }
  const auto state = target.state();
  const auto plates = target.xyza_list();
  const double yaw = std::atan2(state.y, state.x);
  const bool spinning = std::abs(state.rotation_speed) > 2.0;
  int best = -1;
  double best_angle = 0;
  int count = 0;
  for (int id = 0; id < 4; ++id) {
    if (!target.geometry_ready(id) && id != target.last_id()) continue;
    const double angle = tools::limit_rad(plates[id].w() - yaw);
    if (spinning) {
      // v0.70 按旋转方向区分来板和离板。
      const double directed = state.rotation_speed > 0 ? angle : -angle;
      if (std::abs(angle) <= coming_angle_ && directed < leaving_angle_) {
        lock_id_ = -1;
        return id;
      }
      continue;
    }
    if (std::abs(angle) > 60.0 / 57.3) continue;
    ++count;
    if (best >= 0 && best == lock_id_) continue;
    if (id == lock_id_ || best < 0 || std::abs(angle) <= best_angle) {
      best = id;
      best_angle = std::abs(angle);
    }
  }
  // 仅在两块板同时可选时保持上一次选择。
  lock_id_ = count > 1 ? best : -1;
  return best;
}

void Aimer::reset()
{
  lock_id_ = -1;
  plan_ = {};
  debug_aim_point = {};
}

std::optional<AimSolution> Aimer::solve_point(
  const Target & base, int fixed_id, double delay, double bullet_speed, double flight_tolerance)
{
  // 第一次仅预测处理与系统延迟，再从同一后验状态迭代飞行时间。
  double fly_time = 0;
  for (int iter = 0; iter <= 10; ++iter) {
    const double hit_dt = delay + fly_time;
    const auto future = base.at(hit_dt);
    const int armor_id = fixed_id >= 0 ? fixed_id : choose_plate(future);
    if (armor_id < 0) return std::nullopt;
    const auto point = future.xyza_list()[armor_id];
    if (!point.allFinite()) return std::nullopt;
    const double distance = std::hypot(point.x(), point.y());
    if (distance < 0.01) return std::nullopt;
    const tools::Trajectory trajectory(bullet_speed, distance, point.z());
    if (
      trajectory.unsolvable || !std::isfinite(trajectory.fly_time) ||
      !std::isfinite(trajectory.pitch))
      return std::nullopt;
    if (iter > 0 && std::abs(trajectory.fly_time - fly_time) < flight_tolerance) {
      return AimSolution{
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
  const std::list<Target> & targets, std::chrono::steady_clock::time_point timestamp,
  double bullet_speed, bool to_now)
{
  plan_ = {};
  debug_aim_point = {};
  if (targets.empty()) {
    reset();
    return {false, false, 0.0, 0.0};
  }
  const auto & base = targets.front();
  const auto state = base.state();
  if (!std::isfinite(bullet_speed) || bullet_speed < 14.0) {
    plan_.reason = "invalid_bullet_speed";
    return {false, false, 0.0, 0.0};
  }
  const auto now = to_now ? std::chrono::steady_clock::now() : timestamp;
  const double process_time = to_now ? tools::delta_time(now, base.time()) : 0.005;
  const double delay =
    process_time + (std::abs(state.rotation_speed) > decision_speed_ ? high_speed_delay_time_
                                                                     : low_speed_delay_time_);
  if (!std::isfinite(delay) || process_time < 0.0) return {false, false, 0.0, 0.0};

  const auto control = solve_point(base, -1, delay, bullet_speed);
  if (!control) {
    plan_.reason = "no_solution";
    return {false, false, 0.0, 0.0};
  }
  plan_.reason = "track";
  plan_.control_point = control->armor;
  plan_.control_hit_dt = control->hit_dt;
  debug_aim_point = control->armor;
  io::Command command{true, false, control->yaw, control->pitch};
  // 固定本帧最终选中的板号，对同一条预测指令曲线做中心差分。
  // 不对相邻帧指令求差，避免把换板跳变当作云台运动。
  constexpr double dt = 0.005;
  // 二阶差分会放大飞行时间迭代的截断误差，三个采样点使用相同的高精度。
  const auto sample = [&](double offset) {
    return solve_point(base, control->armor.armor_id, delay + offset, bullet_speed, 1e-8);
  };
  const auto before = sample(-dt);
  const auto middle = sample(0);
  const auto after = sample(dt);
  if (before && middle && after) {
    const double left = tools::limit_rad(middle->yaw - before->yaw);
    const double right = tools::limit_rad(after->yaw - middle->yaw);
    command.yaw_vel = (right + left) / (2 * dt);
    command.yaw_acc = (right - left) / (dt * dt);
    command.pitch_vel = (after->pitch - before->pitch) / (2 * dt);
    command.pitch_acc = (after->pitch - 2 * middle->pitch + before->pitch) / (dt * dt);
  }
  return command;
}
}  // namespace auto_aim
