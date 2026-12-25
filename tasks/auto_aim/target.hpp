#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <array>
#include <chrono>
#include <cstddef>

#include "armor.hpp"
#include "rmcs_ekf/rmcs_ekf.hpp"

namespace auto_aim
{
// 目标快照。外推不改变跟踪器的状态和协方差。
class Target
{
public:
  ArmorName name = not_armor;
  ArmorType armor_type = small;
  ArmorPriority priority = fifth;
  std::size_t track_id = 0;
  bool tracking = false;  // 仅目标已确认时允许发弹；detecting / temp_lost 只跟随。

  static Target synthetic(double x, double vyaw, double radius, double h);

  Target at(double dt) const;
  std::chrono::steady_clock::time_point time() const { return t_; }
  rmcs_ekf::State state() const { return rmcs_ekf::state_components(x_); }
  std::array<rmcs_ekf::Armor3d, 4> full() const { return rmcs_ekf::armor_poses(x_); }
  std::array<Eigen::Vector4d, 4> xyza_list() const;
  int last_id() const { return last_id_; }
  bool geometry_ready(int id) const { return ready_[id % 2]; }
  bool plate_available(int id) const
  {
    return geometry_ready(id) || observed_[id] || id == last_id_;
  }

private:
  friend class Tracker;
  Target() = default;
  Target(
    const Armor & armor, const rmcs_ekf::RobotModel & model,
    std::chrono::steady_clock::time_point t, std::size_t id);
  void update(const rmcs_ekf::RobotModel & model, std::chrono::steady_clock::time_point t);

  std::chrono::steady_clock::time_point t_{};
  rmcs_ekf::StateVector x_ = rmcs_ekf::StateVector::Zero();
  std::array<bool, 2> ready_{};
  std::array<bool, 4> observed_{};
  int last_id_ = -1;
};
}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
