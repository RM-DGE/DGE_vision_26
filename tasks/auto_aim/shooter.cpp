#include "shooter.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "solver.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
Shooter::Shooter(const std::string & config_path)
{
  const auto yaml = YAML::LoadFile(config_path);
  width_m_ = yaml["shoot_width_m"].as<double>(0.12);
  height_m_ = yaml["shoot_height_m"].as<double>(0.08);
  distance_cap_m_ = yaml["shoot_distance_cap_m"].as<double>(5.0);
  max_imu_age_ms_ = yaml["shoot_max_imu_age_ms"].as<double>(20.0);
  auto_fire_ = yaml["auto_fire"].as<bool>();
  for (double value : {width_m_, height_m_, distance_cap_m_, max_imu_age_ms_})
    if (!std::isfinite(value) || value <= 0.0)
      throw std::invalid_argument("Shooter dimensions, distance cap and IMU age must be positive");
}

bool Shooter::shoot(
  const io::Command & command, const FirePlan & plan, const tools::time_sync::ImuQuery & attitude,
  const Solver & solver)
{
  diagnostics_ = {};
  if (
    !attitude.valid() || attitude.left_time != attitude.right_time ||
    !attitude.q.coeffs().allFinite() || std::abs(attitude.q.squaredNorm() - 1.0) > 0.1) {
    diagnostics_.reason = "invalid_imu";
    return false;
  }
  diagnostics_.imu_age_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - attitude.right_time)
                              .count();
  if (diagnostics_.imu_age_ms < 0.0 || diagnostics_.imu_age_ms > max_imu_age_ms_) {
    diagnostics_.reason = "imu_age";
    return false;
  }
  const auto ypr = tools::eulers(solver.R_gimbal2world(attitude.q.normalized()), 2, 1, 0);
  return evaluate(command, plan, ypr);
}

bool Shooter::shoot(
  const io::Command & command, const FirePlan & plan, const Eigen::Vector3d & gimbal_pos)
{
  diagnostics_ = {};
  return evaluate(command, plan, gimbal_pos);
}

bool Shooter::shoot(
  const io::Command & command, const Aimer & aimer, const std::list<Target> & targets,
  const tools::time_sync::ImuQuery & attitude, const Solver & solver)
{
  return shoot(command, targets.empty() ? FirePlan{} : aimer.fire_plan(), attitude, solver);
}

bool Shooter::shoot(
  const io::Command & command, const Aimer & aimer, const std::list<Target> & targets,
  const Eigen::Vector3d & gimbal_pos)
{
  return shoot(command, targets.empty() ? FirePlan{} : aimer.fire_plan(), gimbal_pos);
}

bool Shooter::evaluate(
  const io::Command & command, const FirePlan & plan, const Eigen::Vector3d & gimbal_pos)
{
  if (
    !auto_fire_ || !command.control || !plan.valid || !plan.control_point.valid ||
    !gimbal_pos.allFinite() || !std::isfinite(command.yaw) || !std::isfinite(command.pitch)) {
    diagnostics_.reason = "disabled_or_invalid_plan";
    return false;
  }
  diagnostics_.reason = "no_real_plate";
  double best_score = std::numeric_limits<double>::infinity();
  for (const auto & candidate : plan.candidates) {
    const auto & aim = candidate.armor.xyza;
    if (
      !candidate.armor.valid || candidate.armor.armor_id < 0 || candidate.armor.armor_id >= 4 ||
      !aim.allFinite() || !std::isfinite(candidate.yaw) || !std::isfinite(candidate.pitch))
      continue;
    const double real_distance = std::hypot(aim.x(), aim.y());
    if (real_distance < 0.01) continue;
    const double bearing = std::atan2(aim.y(), aim.x());
    if (std::cos(tools::limit_rad(aim.w() - bearing)) <= 1e-6) continue;

    // 等比缩放容差计算坐标以保留仰角，距离上限仅用于接受窗口。
    const double ratio = std::min(real_distance, distance_cap_m_) / real_distance;
    const Eigen::Vector3d point = aim.head<3>() * ratio;
    const double distance = real_distance * ratio;
    const Eigen::Vector2d edge(
      -std::sin(aim.w()) * 0.5 * width_m_, std::cos(aim.w()) * 0.5 * width_m_);
    const double left =
      tools::limit_rad(std::atan2(point.y() + edge.y(), point.x() + edge.x()) - bearing);
    const double right =
      tools::limit_rad(std::atan2(point.y() - edge.y(), point.x() - edge.x()) - bearing);
    if (left * right >= 0.0) continue;
    const double yaw_window = std::min(std::abs(left), std::abs(right));
    const double center_pitch = -std::atan2(point.z(), distance);
    // 竖直容差独立配置，不随装甲板水平侧转收窄。
    const double lower = -std::atan2(point.z() + 0.5 * height_m_, distance) - center_pitch;
    const double upper = -std::atan2(point.z() - 0.5 * height_m_, distance) - center_pitch;
    const double yaw_error = tools::limit_rad(gimbal_pos[0] - candidate.yaw);
    const double pitch_error = gimbal_pos[1] - candidate.pitch;
    const double control_yaw_error = tools::limit_rad(command.yaw - candidate.yaw);
    const double control_pitch_error = command.pitch - candidate.pitch;
    const bool on_ray = std::abs(control_yaw_error) < yaw_window && control_pitch_error >= lower &&
                        control_pitch_error <= upper;
    const bool yaw_ok = std::abs(yaw_error) < yaw_window;
    const bool pitch_ok = pitch_error >= lower && pitch_error <= upper;
    const double score = std::abs(yaw_error) / yaw_window +
                         std::abs(pitch_error) / std::max(1e-9, upper - lower) +
                         std::abs(control_yaw_error) / yaw_window;
    if (score < best_score || (on_ray && yaw_ok && pitch_ok)) {
      best_score = score;
      diagnostics_.plate_id = candidate.armor.armor_id;
      diagnostics_.yaw_error = yaw_error;
      diagnostics_.pitch_error = pitch_error;
      diagnostics_.control_yaw_error = control_yaw_error;
      diagnostics_.control_pitch_error = control_pitch_error;
      diagnostics_.yaw_window = yaw_window;
      diagnostics_.pitch_lower = lower;
      diagnostics_.pitch_upper = upper;
      if (!on_ray) {
        diagnostics_.reason = "plate_off_control_ray";
      } else if (!yaw_ok) {
        diagnostics_.reason = "yaw_error";
      } else if (!pitch_ok) {
        diagnostics_.reason = "pitch_error";
      } else {
        diagnostics_.reason = "allowed";
      }
    }
    if (on_ray && yaw_ok && pitch_ok) return true;
  }
  return false;
}
}  // namespace auto_aim
