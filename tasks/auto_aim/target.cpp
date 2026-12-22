#include "target.hpp"

#include "tools/math_tools.hpp"

namespace auto_aim
{
Target::Target(
  const Armor & armor, const rmcs_ekf::RobotModel & model, std::chrono::steady_clock::time_point t,
  std::size_t id)
: name(armor.name), armor_type(armor.type), priority(armor.priority), track_id(id)
{
  update(model, t);
}

Target Target::synthetic(double x, double vyaw, double radius, double h)
{
  Target target;
  target.x_ << x, 0, 0, 0, 0, 0, 0, vyaw, radius, radius, h;
  target.ready_ = {true, true};
  return target;
}

void Target::update(const rmcs_ekf::RobotModel & model, std::chrono::steady_clock::time_point t)
{
  t_ = t;
  x_ = model.state();
  last_id_ = model.last_id();
  ready_ = model.geometry_ready();
}

Target Target::at(double dt) const
{
  auto copy = *this;
  copy.x_ = rmcs_ekf::extrapolate(x_, dt);
  copy.t_ += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(dt));
  return copy;
}

std::array<Eigen::Vector4d, 4> Target::xyza_list() const
{
  std::array<Eigen::Vector4d, 4> result;
  for (const auto & plate : full()) {
    const auto & p = plate.translation;
    const double yaw = tools::limit_rad(x_[6] + plate.id * CV_PI / 2 + CV_PI);
    result[plate.id] = {p.x(), p.y(), p.z(), yaw};
  }
  return result;
}
}  // namespace auto_aim
