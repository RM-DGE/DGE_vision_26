#ifndef AUTO_AIM__FIRE_CONTROL_HPP
#define AUTO_AIM__FIRE_CONTROL_HPP

#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "target.hpp"

namespace auto_aim
{
struct AimPoint
{
  bool valid = false;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  int armor_id = -1;
};

enum class FireMode
{
  track,
  boundary,
  center
};
const char * fire_mode_name(FireMode mode);

struct FireControlConfig
{
  double max_half_window = M_PI / 3.0;
  double max_yaw_speed = 3.0;
  double max_yaw_acc = 100.0;
  double capability_ratio = 0.8;
  double window_hysteresis = 0.2;
  double mode_min_dwell = 0.04;
  double degraded_enter_speed = 12.0;
  double degraded_exit_speed = 10.0;
  double zero_window_hold = 0.08;
  double recover_half_window = 3.0 * M_PI / 180.0;
};
FireControlConfig load_fire_control_config(const std::string & path);

// RMCS 四板锯齿波模型，返回目标本体角度半窗口，单位 rad。
double tracking_half_window(
  double distance, double radius, double rotation_speed, const FireControlConfig & config);
bool fire_plate_eligible(const Target & target, int id);
double fire_plate_angle(const Target & target, const Eigen::Vector4d & plate);

struct FireSelection
{
  bool valid = false;
  FireMode mode = FireMode::boundary;
  int plate_id = -1;
  int reference_plate = -1;
  double half_window = 0.0;
  double enter_window = 0.0;
  double boundary_offset = 0.0;
  const char * reason = "no_target";
};

struct FireCandidate
{
  AimPoint armor;
  double yaw = 0.0;
  double pitch = 0.0;
  double hit_dt = 0.0;  // 相对目标后验时刻的命中时间，含处理、发射和飞行延迟。
};

struct FirePlan
{
  bool valid = false;
  FireMode mode = FireMode::boundary;
  AimPoint control_point;
  std::vector<FireCandidate> candidates;
  int locked_plate = -1;
  int height_group = -1;
  double half_window = 0.0;
  double enter_window = 0.0;
  double control_hit_dt = 0.0;
  std::chrono::steady_clock::time_point decision_time{};
  const char * reason = "no_target";
};

class FireControl
{
public:
  explicit FireControl(const FireControlConfig & config);
  FireSelection select(const Target & target, std::chrono::steady_clock::time_point now);
  void reset();
  void release_plate() { locked_plate_ = -1; }

private:
  FireControlConfig config_;
  bool initialized_ = false;
  FireMode mode_ = FireMode::boundary;
  int locked_plate_ = -1;
  int height_group_ = -1;
  ArmorName target_name_ = ArmorName::not_armor;
  std::chrono::steady_clock::time_point mode_since_{};
  std::chrono::steady_clock::time_point last_time_{};
  std::optional<std::chrono::steady_clock::time_point> zero_since_;
};
}  // namespace auto_aim
#endif  // AUTO_AIM__FIRE_CONTROL_HPP
