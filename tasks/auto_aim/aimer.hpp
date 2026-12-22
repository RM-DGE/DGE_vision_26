#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <list>

#include "fire_control.hpp"
#include "io/command.hpp"

namespace auto_aim
{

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
  FireControl fire_control_;
  FirePlan plan_;
  double yaw_offset_;
  double pitch_offset_;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  std::optional<FireCandidate> solve_point(
    const Target & base, const FireSelection & selection, int armor_id, double delay,
    double bullet_speed) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
