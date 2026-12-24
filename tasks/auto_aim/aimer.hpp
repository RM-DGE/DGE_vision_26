#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <optional>

#include "io/command.hpp"
#include "target.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid = false;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  int armor_id = -1;
};

struct AimSolution
{
  AimPoint armor;
  double yaw = 0.0;
  double pitch = 0.0;
  double hit_dt = 0.0;  // 相对目标后验时刻的命中时间，含处理、发射和飞行延迟。
};

struct FirePlan
{
  AimPoint control_point;
  double control_hit_dt = 0.0;
  const char * reason = "no_target";
};

class Aimer
{
public:
  AimPoint debug_aim_point;
  explicit Aimer(const std::string & config_path);
  io::Command aim(
    const std::list<Target> & targets, std::chrono::steady_clock::time_point timestamp,
    double bullet_speed, bool to_now = true);

  const FirePlan & fire_plan() const { return plan_; }
  void reset();

private:
  int choose_plate(const Target & target);
  double coming_angle_, leaving_angle_;
  int lock_id_ = -1;
  std::size_t track_id_ = 0;
  FirePlan plan_;
  double yaw_offset_;
  double pitch_offset_;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  std::optional<AimSolution> solve_point(
    const Target & base, int fixed_id, double delay, double bullet_speed,
    double flight_tolerance = 0.001);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
