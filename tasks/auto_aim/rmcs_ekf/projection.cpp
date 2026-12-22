#include "projection.hpp"

#include <cmath>

namespace rmcs_ekf
{
Armor3d armor_pose(const StateVector & x, int id)
{
  const int group = id % 2;
  const double yaw = x[6] + id * CV_PI / 2;
  const Eigen::Vector3d radial(std::cos(yaw), std::sin(yaw), 0);
  Armor3d plate;
  plate.id = id;
  plate.translation = x.head<3>() + radial * x[8 + group];
  plate.translation.z() += group * x[10];
  // 板坐标系的 x 轴指向车心，y 轴指向左灯条
  plate.orientation = Eigen::AngleAxisd(yaw + CV_PI, Eigen::Vector3d::UnitZ()) *
                      Eigen::AngleAxisd(kPitch, Eigen::Vector3d::UnitY());
  return plate;
}

std::array<Armor3d, 4> armor_poses(const StateVector & x)
{
  return {armor_pose(x, 0), armor_pose(x, 1), armor_pose(x, 2), armor_pose(x, 3)};
}

Projector::Projector(const CameraFeature & camera)
: camera_(camera), world_to_camera_(camera.R_camera2world.transpose())
{
}

bool Projector::front_facing(const Armor3d & plate) const
{
  const Eigen::Vector3d ray = camera_.translation - plate.translation;
  return (plate.orientation.conjugate() * ray).x() < 0;
}

std::optional<PixelProjection> Projector::project(
  const StateVector & x, const Armor3d & plate, bool right) const
{
  const auto & c = camera_;
  const Eigen::Vector3d center =
    plate.translation +
    plate.orientation * Eigen::Vector3d(0, right ? -kSmallArmorWidth / 2 : kSmallArmorWidth / 2, 0);
  const Eigen::Vector3d top = plate.orientation * Eigen::Vector3d(0, 0, kLightbarHeight / 2);
  Eigen::Vector3d radial = plate.translation - x.head<3>();
  radial.z() = 0;
  radial.normalize();

  PixelProjection out;
  for (int e = 0; e < 2; ++e) {
    const Eigen::Vector3d b = center + (e == 0 ? 1 : -1) * top;
    const Eigen::Vector3d q = world_to_camera_ * (b - c.translation);
    if (!q.allFinite() || q.z() <= 0.1) return std::nullopt;
    const double nx = q.x() / q.z(), ny = q.y() / q.z(), s = nx * nx + ny * ny;
    const auto & k = c.distort_coeff;
    const double L = 1 + k[0] * s + k[1] * s * s + k[4] * s * s * s;
    const double Lx = 2 * nx * (k[0] + 2 * k[1] * s + 3 * k[4] * s * s);
    const double Ly = 2 * ny * (k[0] + 2 * k[1] * s + 3 * k[4] * s * s);
    out.value[2 * e] =
      c.camera_matrix(0, 0) * (nx * L + 2 * k[2] * nx * ny + k[3] * (s + 2 * nx * nx)) +
      c.camera_matrix(0, 2);
    out.value[2 * e + 1] =
      c.camera_matrix(1, 1) * (ny * L + k[2] * (s + 2 * ny * ny) + 2 * k[3] * nx * ny) +
      c.camera_matrix(1, 2);
    Eigen::Matrix2d D;
    D << L + nx * Lx + 2 * k[2] * ny + 6 * k[3] * nx, nx * Ly + 2 * k[2] * nx + 2 * k[3] * ny,
      ny * Lx + 2 * k[2] * nx + 2 * k[3] * ny, L + ny * Ly + 6 * k[2] * ny + 2 * k[3] * nx;
    D.row(0) *= c.camera_matrix(0, 0);
    D.row(1) *= c.camera_matrix(1, 1);
    Eigen::Matrix<double, 2, 3> N;
    N << 1 / q.z(), 0, -nx / q.z(), 0, 1 / q.z(), -ny / q.z();
    Eigen::Matrix<double, 3, 11> B = Eigen::Matrix<double, 3, 11>::Zero();
    B.leftCols<3>().setIdentity();
    B.col(6) = Eigen::Vector3d::UnitZ().cross(b - x.head<3>());
    const int group = plate.id % 2;
    B.col(8 + group) = radial;
    if (group == 1) B(2, 10) = 1;
    out.jacobian.middleRows<2>(2 * e) = D * N * world_to_camera_ * B;
  }
  if (!out.value.allFinite() || !out.jacobian.allFinite()) return std::nullopt;
  return out;
}
}  // namespace rmcs_ekf
