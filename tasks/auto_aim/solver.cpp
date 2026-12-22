#include "solver.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <vector>

#include "rmcs_ekf/projection.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
constexpr double kLargeArmorWidth = 0.230;  // 仅供通用重投影显示
using rmcs_ekf::kLightbarHeight;
using rmcs_ekf::kSmallArmorWidth;

const std::vector<cv::Point3f> BIG_ARMOR_POINTS{
  {0, kLargeArmorWidth / 2, kLightbarHeight / 2},
  {0, -kLargeArmorWidth / 2, kLightbarHeight / 2},
  {0, -kLargeArmorWidth / 2, -kLightbarHeight / 2},
  {0, kLargeArmorWidth / 2, -kLightbarHeight / 2}};
const std::vector<cv::Point3f> SMALL_ARMOR_POINTS{
  {0, kSmallArmorWidth / 2, kLightbarHeight / 2},
  {0, -kSmallArmorWidth / 2, kLightbarHeight / 2},
  {0, -kSmallArmorWidth / 2, -kLightbarHeight / 2},
  {0, kSmallArmorWidth / 2, -kLightbarHeight / 2}};

Solver::Solver(const std::string & config_path) : R_gimbal2world_(Eigen::Matrix3d::Identity())
{
  auto yaml = YAML::LoadFile(config_path);
  if (yaml["ekf"]) ekf_config_ = rmcs_ekf::load_config(yaml["ekf"]);

  using Rotation = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
  R_gimbal2imubody_ = Rotation(yaml["R_gimbal2imubody"].as<std::array<double, 9>>().data());
  R_camera2gimbal_ = Rotation(yaml["R_camera2gimbal"].as<std::array<double, 9>>().data());
  t_camera2gimbal_ = Eigen::Vector3d(yaml["t_camera2gimbal"].as<std::array<double, 3>>().data());
  camera_.camera_matrix = cv::Matx33d(yaml["camera_matrix"].as<std::array<double, 9>>().data());
  camera_.distort_coeff =
    cv::Vec<double, 5>(yaml["distort_coeffs"].as<std::array<double, 5>>().data());
  camera_.R_camera2world = R_camera2gimbal_;
  camera_.translation = t_camera2gimbal_;
}

Eigen::Matrix3d Solver::R_gimbal2world() const { return R_gimbal2world_; }

void Solver::set_R_gimbal2world(const Eigen::Quaterniond & q)
{
  R_gimbal2world_ = R_gimbal2world(q);
  camera_.R_camera2world = R_gimbal2world_ * R_camera2gimbal_;
  camera_.translation = R_gimbal2world_ * t_camera2gimbal_;
}

Eigen::Matrix3d Solver::R_gimbal2world(const Eigen::Quaterniond & q) const
{
  Eigen::Matrix3d R_imubody2imuabs = q.toRotationMatrix();
  return R_gimbal2imubody_.transpose() * R_imubody2imuabs * R_gimbal2imubody_;
}

std::optional<rmcs_ekf::StateVector> Solver::solve(Armor & armor) const
{
  using X = rmcs_ekf::StateVector;
  using Residual = rmcs_ekf::Measurement;
  using Jacobian = Eigen::Matrix<double, 8, 4>;
  armor.pose_valid = false;
  armor.pose_rms_px = std::numeric_limits<double>::quiet_NaN();
  armor.pose_status = "invalid_corners";
  if (!armor.four_plate() || !armor.valid_corners()) return std::nullopt;

  const auto & p = armor.points;
  const float w = .5 * kSmallArmorWidth;
  const float h = .5 * kLightbarHeight;
  const std::vector<cv::Point3f> shape{{-w, -h, 0}, {-w, h, 0}, {w, h, 0}, {w, -h, 0}};
  const std::vector<cv::Point2f> image{p[0], p[3], p[2], p[1]};
  std::vector<cv::Vec3d> rotations, translations;
  armor.pose_status = "no_valid_pose";
  if (!cv::solvePnPGeneric(
        shape, image, camera_.camera_matrix, camera_.distort_coeff, rotations, translations, false,
        cv::SOLVEPNP_IPPE))
    return std::nullopt;

  const rmcs_ekf::Projector projector(camera_);
  const Residual z = rmcs_ekf::Armor2d{armor.observation_id, p[0], p[1], p[2], p[3]}.pixels();
  const auto evaluate = [&](const X & x, Residual & r, Jacobian & H) {
    const auto plate = rmcs_ekf::armor_pose(x, 0);
    for (int i = 0; i < 2; ++i) {
      const auto bar = projector.project(x, plate, i == 1);
      if (!bar) return false;
      r.segment<4>(4 * i) = bar->value - z.segment<4>(4 * i);
      H.block<4, 3>(4 * i, 0) = bar->jacobian.leftCols<3>();
      H.block<4, 1>(4 * i, 3) = bar->jacobian.col(6);
    }
    return true;
  };

  struct Candidate
  {
    X x;
    double cost;
  };
  std::vector<Candidate> candidates;
  for (std::size_t i = 0; i < rotations.size(); ++i) {
    cv::Mat rotation;
    cv::Rodrigues(rotations[i], rotation);
    Eigen::Matrix3d R;
    cv::cv2eigen(rotation, R);
    const Eigen::Vector3d t(translations[i].val);
    if (!t.allFinite() || t.z() <= .1) continue;
    Eigen::Vector3d inward = camera_.R_camera2world * R.col(2);
    inward.z() = 0;
    if (inward.squaredNorm() < 1e-12) continue;
    inward.normalize();
    X x = X::Zero();
    x[8] = x[9] = rmcs_ekf::kInitialRadius;
    x.head<3>() = camera_.R_camera2world * t + camera_.translation + x[8] * inward;
    x[6] = std::atan2(-inward.y(), -inward.x());

    Residual r;
    Jacobian H;
    if (!evaluate(x, r, H)) continue;
    double cost = r.squaredNorm();
    // 固定装甲板倾角和初始半径，只拟合车心与相位。
    for (int iteration = 0; iteration < 20; ++iteration) {
      const Eigen::Matrix4d normal = H.transpose() * H;
      const Eigen::Vector4d scale = normal.diagonal().cwiseMax(1e-9).cwiseSqrt().cwiseInverse();
      Eigen::Matrix4d system = scale.asDiagonal() * normal * scale.asDiagonal();
      system.diagonal().array() += 1e-6;
      const Eigen::Vector4d step =
        -(scale.asDiagonal() * system.ldlt().solve(scale.asDiagonal() * H.transpose() * r));
      if (!step.allFinite() || step.norm() < 1e-9) break;
      bool accepted = false;
      for (int line = 0; line < 8; ++line) {
        const Eigen::Vector4d delta = std::ldexp(1.0, -line) * step;
        X next = x;
        next.head<3>() += delta.head<3>();
        next[6] = std::remainder(next[6] + delta[3], 2 * CV_PI);
        Residual nr;
        Jacobian nh;
        if (evaluate(next, nr, nh) && nr.squaredNorm() < cost) {
          x = next;
          r = nr;
          H = nh;
          cost = r.squaredNorm();
          accepted = true;
          break;
        }
      }
      if (!accepted) break;
    }

    if (
      projector.front_facing(rmcs_ekf::armor_pose(x, 0)) &&
      std::sqrt(cost / 4) <= ekf_config_.init_max_rms_px)
      candidates.push_back({x, cost});
  }

  if (candidates.empty()) return std::nullopt;
  std::sort(candidates.begin(), candidates.end(), [](const auto & a, const auto & b) {
    return a.cost < b.cost;
  });
  const auto & best = candidates.front();
  const auto pose = rmcs_ekf::armor_pose(best.x, 0);
  if (candidates.size() > 1) {
    const auto other = rmcs_ekf::armor_pose(candidates[1].x, 0);
    const bool distinct = (pose.translation - other.translation).norm() >= .02 ||
                          pose.orientation.angularDistance(other.orientation) >= 2 * CV_PI / 180;
    if (distinct && candidates[1].cost - best.cost < 2 * ekf_config_.noise_observation) {
      armor.pose_status = "ambiguous_pose";
      return std::nullopt;
    }
  }

  const Eigen::Matrix3d rotation = pose.orientation.toRotationMatrix();
  armor.xyz_in_world = pose.translation;
  armor.ypr_in_world = tools::eulers(rotation, 2, 1, 0);
  armor.pose_rms_px = std::sqrt(best.cost / 4);
  armor.pose_valid = true;
  armor.pose_status = "valid";
  return best.x;
}

void Solver::prepare_display(std::list<Armor> & armors) const
{
  for (auto & armor : armors)
    if (armor.pose_status == "not_solved") solve(armor);
}

std::vector<cv::Point2f> Solver::reproject_armor(
  const Eigen::Vector3d & xyz_in_world, double yaw, ArmorType type, ArmorName name) const
{
  const double pitch = name == outpost ? -rmcs_ekf::kPitch : rmcs_ekf::kPitch;
  const Eigen::Matrix3d R_armor2world = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                                         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()))
                                          .toRotationMatrix();
  const Eigen::Matrix3d R_armor2camera = camera_.R_camera2world.transpose() * R_armor2world;
  const Eigen::Vector3d t_armor2camera =
    camera_.R_camera2world.transpose() * (xyz_in_world - camera_.translation);

  cv::Vec3d rvec;
  cv::Mat R_armor2camera_cv;
  cv::eigen2cv(R_armor2camera, R_armor2camera_cv);
  cv::Rodrigues(R_armor2camera_cv, rvec);
  cv::Vec3d tvec(t_armor2camera[0], t_armor2camera[1], t_armor2camera[2]);

  std::vector<cv::Point2f> image_points;
  const auto & object_points = (type == ArmorType::big) ? BIG_ARMOR_POINTS : SMALL_ARMOR_POINTS;
  cv::projectPoints(
    object_points, rvec, tvec, camera_.camera_matrix, camera_.distort_coeff, image_points);
  return image_points;
}

std::vector<cv::Point2f> Solver::world2pixel(const std::vector<cv::Point3f> & world_points) const
{
  std::vector<cv::Point3f> points;
  for (const auto & p : world_points) {
    const Eigen::Vector3d q =
      camera_.R_camera2world.transpose() * (Eigen::Vector3d(p.x, p.y, p.z) - camera_.translation);
    if (q.z() > 0) points.emplace_back(q.x(), q.y(), q.z());
  }
  if (points.empty()) return {};
  std::vector<cv::Point2f> pixels;
  cv::projectPoints(
    points, cv::Vec3d::all(0), cv::Vec3d::all(0), camera_.camera_matrix, camera_.distort_coeff,
    pixels);
  return pixels;
}
}  // namespace auto_aim
