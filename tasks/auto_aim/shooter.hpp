#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <list>
#include <string>

#include "aimer.hpp"
#include "io/command.hpp"

namespace auto_aim
{
struct ShotDiagnostics
{
  const char * reason = "not_evaluated";
  int plate_id = -1;
  double yaw_error = 0.0;
  double yaw_window = 0.0;
  double command_diff = 0.0;
  double command_jump_limit = 0.0;
  double rotation_speed = 0.0;
  double distance = 0.0;
  double judge_distance = 0.0;
};

// SP25 风格的 yaw 发弹判断：比较当前指令、上一帧指令和当前云台 yaw。
class Shooter
{
public:
  Shooter(const std::string & config_path);

  bool shoot(
    const io::Command & command, const Aimer & aimer, const std::list<Target> & targets,
    const Eigen::Vector3d & gimbal_pos);
  // 外部绕过 shoot() 直接发送禁用指令时，同步清空上一帧指令历史。
  void reset();
  const ShotDiagnostics & diagnostics() const { return diagnostics_; }

private:
  io::Command last_command_;
  double judge_distance_;
  double first_tolerance_;
  double second_tolerance_;
  bool auto_fire_;
  ShotDiagnostics diagnostics_;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP
