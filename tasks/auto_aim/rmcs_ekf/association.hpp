#ifndef AUTO_AIM__RMCS_EKF__ASSOCIATION_HPP
#define AUTO_AIM__RMCS_EKF__ASSOCIATION_HPP

#include "projection.hpp"

namespace rmcs_ekf
{
using PixelJacobian = Eigen::Matrix<double, 8, 11>;

struct PlateProjection
{
  Measurement pixels;
  PixelJacobian H;
};

struct ArmorMatch
{
  int id;
  Measurement residual;
  PixelJacobian H;
};

std::optional<PlateProjection> project_plate(
  const Projector & projector, const Armor3d & pose, const StateVector & x);

std::vector<ArmorMatch> associate_armors(
  const StateVector & x, const Covariance & P, const Projector & projector,
  const std::vector<Armor2d> & observations, const Config & config, UpdateReport & report);
}  // namespace rmcs_ekf

#endif  // AUTO_AIM__RMCS_EKF__ASSOCIATION_HPP
