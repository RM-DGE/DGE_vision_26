#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <string>

#include "fire_control.hpp"
#include "io/command.hpp"
#include "tools/imu_time_buffer.hpp"

namespace auto_aim
{
class Solver;
struct ShotDiagnostics
{
  const char * reason = "not_evaluated";
  int plate_id = -1;
  double imu_age_ms = -1.0;
  double yaw_error = 0.0;
  double pitch_error = 0.0;
  double control_yaw_error = 0.0;
  double control_pitch_error = 0.0;
  double yaw_window = 0.0;
  double pitch_lower = 0.0;
  double pitch_upper = 0.0;
};

class Shooter
{
public:
  Shooter(const std::string & config_path);

  bool shoot(
    const io::Command & command, const FirePlan & plan, const tools::time_sync::ImuQuery & attitude,
    const Solver & solver);
  bool shoot(
    const io::Command & command, const FirePlan & plan, const Eigen::Vector3d & gimbal_pos);
  const ShotDiagnostics & diagnostics() const { return diagnostics_; }

private:
  double width_m_;
  double height_m_;
  double max_imu_age_ms_;
  double distance_cap_m_;
  bool auto_fire_;
  ShotDiagnostics diagnostics_;
  bool evaluate(
    const io::Command & command, const FirePlan & plan, const Eigen::Vector3d & gimbal_pos);
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP
