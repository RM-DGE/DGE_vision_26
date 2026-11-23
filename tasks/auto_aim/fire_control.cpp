#include "fire_control.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "tools/math_tools.hpp"

namespace auto_aim
{
const char * fire_mode_name(FireMode mode)
{
  switch (mode) {
    case FireMode::track:
      return "track";
    case FireMode::boundary:
      return "boundary";
    case FireMode::center:
      return "center";
  }
  return "invalid";
}

FireControlConfig load_fire_control_config(const std::string & path)
{
  FireControlConfig config;
  const auto yaml = YAML::LoadFile(path)["fire_control"];
  if (!yaml) return config;
  config.max_half_window = yaml["attack_window_deg"].as<double>(120.0) * M_PI / 360.0;
  config.max_yaw_speed = yaml["max_yaw_speed"].as<double>(config.max_yaw_speed);
  config.max_yaw_acc = yaml["max_yaw_acc"].as<double>(config.max_yaw_acc);
  config.capability_ratio = yaml["capability_ratio"].as<double>(config.capability_ratio);
  config.window_hysteresis = yaml["window_hysteresis"].as<double>(config.window_hysteresis);
  config.mode_min_dwell = yaml["mode_min_dwell_ms"].as<double>(40.0) / 1000.0;
  config.degraded_enter_speed =
    yaml["degraded_enter_speed"].as<double>(config.degraded_enter_speed);
  config.degraded_exit_speed = yaml["degraded_exit_speed"].as<double>(config.degraded_exit_speed);
  config.zero_window_hold = yaml["zero_window_hold_ms"].as<double>(80.0) / 1000.0;
  config.recover_half_window = yaml["recover_window_deg"].as<double>(3.0) * M_PI / 180.0;
  return config;
}

double tracking_half_window(
  double distance, double radius, double rotation_speed, const FireControlConfig & config)
{
  if (
    !std::isfinite(distance) || !std::isfinite(radius) || !std::isfinite(rotation_speed) ||
    distance <= radius || radius <= 0.0)
    return 0.0;
  const double omega = std::abs(rotation_speed);
  if (omega < 0.1) return std::numeric_limits<double>::infinity();

  // 移植南理 rmcs_auto_aim_v2 的 get_attack_window 四板锯齿波公式。
  const double length = std::sqrt(
    distance * distance + radius * radius - 2.0 * distance * radius * std::cos(M_PI / 4.0));
  const double stroke = 2.0 * std::asin(radius * std::sin(M_PI / 4.0) / length);
  const double cycle_time = M_PI / (2.0 * omega);
  const double track_speed = stroke / cycle_time;
  const double max_speed = config.max_yaw_speed * config.capability_ratio;
  const double max_acc = config.max_yaw_acc * config.capability_ratio;
  if (!(max_speed > 0.0) || !(max_acc > 0.0)) return 0.0;
  double stable_window;
  if (std::sqrt(stroke * max_acc) <= max_speed + track_speed) {
    stable_window = stroke - 2.0 * track_speed * std::sqrt(stroke / max_acc);
  } else {
    stable_window = max_speed * stroke / (max_speed + track_speed) -
                    track_speed * (max_speed + track_speed) / max_acc;
  }
  stable_window = std::max(0.0, stable_window);
  const double phi = stable_window * 0.5;
  const double sin_sum = distance / radius * std::sin(phi);
  if (sin_sum >= 1.0) return std::numeric_limits<double>::infinity();
  return std::max(0.0, std::asin(sin_sum) - phi);
}

bool fire_plate_eligible(const Target & target, int id)
{
  return id >= 0 && id < 4 && (target.geometry_ready(id) || id == target.last_id());
}

double fire_plate_angle(const Target & target, const Eigen::Vector4d & plate)
{
  const auto state = target.state();
  return tools::limit_rad(plate.w() - std::atan2(state.y, state.x));
}

FireControl::FireControl(const FireControlConfig & config) : config_(config)
{
  const auto & limits = config_;
  for (double value :
       {limits.max_half_window, limits.max_yaw_speed, limits.max_yaw_acc, limits.capability_ratio,
        limits.degraded_enter_speed, limits.recover_half_window})
    if (!std::isfinite(value) || value <= 0.0)
      throw std::invalid_argument("Invalid fire-control limit");
  for (double value :
       {limits.window_hysteresis, limits.mode_min_dwell, limits.degraded_exit_speed,
        limits.zero_window_hold})
    if (!std::isfinite(value) || value < 0.0)
      throw std::invalid_argument("Invalid fire-control hysteresis");
  if (
    limits.max_half_window >= M_PI / 2.0 || limits.capability_ratio > 1.0 ||
    limits.window_hysteresis >= 1.0 || limits.degraded_exit_speed >= limits.degraded_enter_speed ||
    limits.recover_half_window > limits.max_half_window)
    throw std::invalid_argument("Inconsistent fire-control limits");
}

void FireControl::reset()
{
  initialized_ = false;
  mode_ = FireMode::boundary;
  locked_plate_ = height_group_ = -1;
  zero_since_.reset();
}

FireSelection FireControl::select(const Target & target, std::chrono::steady_clock::time_point now)
{
  if (initialized_ && (now < last_time_ || target.name != target_name_)) reset();
  last_time_ = now;
  target_name_ = target.name;
  FireSelection result;
  const auto state = target.state();
  const auto plates = target.xyza_list();
  const double distance = std::hypot(state.x, state.y);
  if (
    !target.checkinit() || !std::isfinite(state.rotation_speed) || !std::isfinite(distance) ||
    distance < 0.01) {
    reset();
    return result;
  }
  double half_window = config_.max_half_window;
  bool available = false;
  for (int i = 0; i < 4; ++i) {
    if (!fire_plate_eligible(target, i) || !plates[i].allFinite()) continue;
    available = true;
    const double radius = std::hypot(plates[i].x() - state.x, plates[i].y() - state.y);
    half_window =
      std::min(half_window, tracking_half_window(distance, radius, state.rotation_speed, config_));
  }
  if (!available) {
    reset();
    return result;
  }
  if (half_window <= 1e-6) {
    if (!zero_since_) zero_since_ = now;
  } else {
    zero_since_.reset();
  }
  const bool zero_timeout =
    zero_since_ &&
    std::chrono::duration<double>(now - *zero_since_).count() >= config_.zero_window_hold;
  const double omega = std::abs(state.rotation_speed);
  const bool recover =
    omega <= config_.degraded_exit_speed && half_window >= config_.recover_half_window;
  const bool need_center = omega >= config_.degraded_enter_speed || zero_timeout ||
                           (initialized_ && mode_ == FireMode::center && !recover);
  const double enter_window = half_window * (1.0 - config_.window_hysteresis);
  const auto in_window = [&](int id, double window) {
    return window > 1e-6 && fire_plate_eligible(target, id) && plates[id].allFinite() &&
           std::abs(fire_plate_angle(target, plates[id])) <= window;
  };
  const bool lock_valid = in_window(locked_plate_, half_window);
  int selected = lock_valid ? locked_plate_ : -1;
  if (selected < 0) {
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i) {
      const double angle = std::abs(fire_plate_angle(target, plates[i]));
      if (in_window(i, enter_window) && angle < best) {
        selected = i;
        best = angle;
      }
    }
  }
  auto wanted = FireMode::boundary;
  if (need_center) {
    wanted = FireMode::center;
  } else if (selected >= 0) {
    wanted = FireMode::track;
  }
  const bool dwell_done =
    !initialized_ ||
    std::chrono::duration<double>(now - mode_since_).count() >= config_.mode_min_dwell;
  const bool forced_exit = initialized_ && mode_ == FireMode::track && !lock_valid;
  const char * reason = "hold";
  if (!initialized_ || (wanted != mode_ && (dwell_done || forced_exit))) {
    mode_ = wanted;
    mode_since_ = now;
    height_group_ = -1;
    if (mode_ == FireMode::center) {
      reason = zero_timeout ? "zero_window" : "speed_degraded";
    } else if (mode_ == FireMode::track) {
      reason = "plate_entered";
    } else {
      reason = "window_empty";
    }
    initialized_ = true;
  } else if (wanted != mode_) {
    reason = "minimum_dwell";
  }
  locked_plate_ = mode_ == FireMode::track ? selected : -1;
  const double boundary = state.rotation_speed < 0.0 ? half_window : -half_window;
  const auto incoming = [&](int group) {
    int best_id = -1;
    double best = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 4; ++i) {
      if (
        !fire_plate_eligible(target, i) || !plates[i].allFinite() || (group >= 0 && i % 2 != group))
        continue;
      const double angle = fire_plate_angle(target, plates[i]);
      // 按旋转方向计算到来板侧边界的相位距离。
      double phase = state.rotation_speed < 0.0 ? angle - boundary : boundary - angle;
      phase = std::fmod(phase + 4.0 * M_PI, 2.0 * M_PI);
      if (phase < best) {
        best = phase;
        best_id = i;
      }
    }
    return best_id;
  };
  int reference = locked_plate_;
  if (mode_ != FireMode::track) {
    reference = incoming(mode_ == FireMode::center ? height_group_ : -1);
    if (reference < 0) reference = incoming(-1);
    if (mode_ == FireMode::center) height_group_ = reference % 2;
  }
  result.valid = reference >= 0;
  result.mode = mode_;
  result.plate_id = locked_plate_;
  result.reference_plate = reference;
  result.half_window = half_window;
  result.enter_window = enter_window;
  result.boundary_offset = boundary;
  result.reason = reason;
  return result;
}
}  // namespace auto_aim
