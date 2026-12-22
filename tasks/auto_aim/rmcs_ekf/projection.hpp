#ifndef AUTO_AIM__RMCS_EKF__PROJECTION_HPP
#define AUTO_AIM__RMCS_EKF__PROJECTION_HPP

#include <optional>

#include "rmcs_ekf.hpp"

namespace rmcs_ekf
{
struct PixelProjection
{
  Eigen::Vector4d value;
  Eigen::Matrix<double, 4, 11> jacobian;
};

class Projector
{
public:
  explicit Projector(const CameraFeature & camera);

  bool front_facing(const Armor3d & plate) const;
  std::optional<PixelProjection> project(
    const StateVector & x, const Armor3d & plate, bool right) const;

private:
  CameraFeature camera_;
  Eigen::Matrix3d world_to_camera_;
};

}  // namespace rmcs_ekf

#endif  // AUTO_AIM__RMCS_EKF__PROJECTION_HPP
