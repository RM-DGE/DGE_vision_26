#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <chrono>
#include <list>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "solver.hpp"
#include "target.hpp"
#include "tasks/omniperception/detection.hpp"

namespace auto_aim
{
enum class FrameStatus
{
  ignored,
  searching,
  initialized,
  processed,
  switching
};

inline const char * to_string(FrameStatus status)
{
  constexpr const char * names[] = {
    "ignored", "searching", "initialized", "processed", "switching"};
  return names[static_cast<int>(status)];
}

struct FrameResult
{
  std::chrono::steady_clock::time_point timestamp{};
  FrameStatus status = FrameStatus::searching;
  double dt = 0;
  rmcs_ekf::UpdateReport update;
};

class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  const std::string & state() const { return state_; }
  std::size_t track_id() const { return target_.track_id; }
  const FrameResult & frame() const { return frame_; }
  const rmcs_ekf::RobotModel & model() const { return model_; }

  std::list<Target> track(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t);

private:
  using Time = std::chrono::steady_clock::time_point;

  Solver & solver_;
  rmcs_ekf::RobotModel model_;
  Color enemy_color_;
  int min_detect_count_, max_temp_lost_count_;
  int detect_count_ = 0, temp_lost_count_ = 0;
  std::string state_ = "lost";
  Target target_;
  FrameResult frame_;
  std::optional<Time> last_timestamp_;
  ArmorName omni_name_ = not_armor;
  ArmorType omni_type_ = small;

  bool prepare(std::list<Armor> & armors, Time t);
  bool set_target(Armor & armor, Time t);
  void update_target(const std::list<Armor> & armors, Time t);
  void state_machine(bool found);
  std::list<Target> targets() const;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
