#ifndef AUTO_AIM__SOLVER_HPP
#define AUTO_AIM__SOLVER_HPP

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <list>
#include <opencv2/core/eigen.hpp>
#include <optional>

#include "armor.hpp"
#include "rmcs_ekf/rmcs_ekf.hpp"

namespace auto_aim
{
class Solver
{
public:
  explicit Solver(const std::string & config_path);

  Eigen::Matrix3d R_gimbal2world() const;
  Eigen::Matrix3d R_gimbal2world(const Eigen::Quaterniond & q) const;

  void set_R_gimbal2world(const Eigen::Quaterniond & q);

  const rmcs_ekf::CameraFeature & camera_feature() const { return camera_; }
  const rmcs_ekf::Config & ekf_config() const { return ekf_config_; }

  std::optional<rmcs_ekf::StateVector> solve(Armor & armor) const;
  void prepare_display(std::list<Armor> & armors) const;

  std::vector<cv::Point2f> reproject_armor(
    const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const;

  std::vector<cv::Point2f> world2pixel(const std::vector<cv::Point3f> & world_points) const;

private:
  rmcs_ekf::Config ekf_config_;
  rmcs_ekf::CameraFeature camera_;
  Eigen::Matrix3d R_gimbal2imubody_;
  Eigen::Matrix3d R_camera2gimbal_;
  Eigen::Vector3d t_camera2gimbal_;
  Eigen::Matrix3d R_gimbal2world_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__SOLVER_HPP
