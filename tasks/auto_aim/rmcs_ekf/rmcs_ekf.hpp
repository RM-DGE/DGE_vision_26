#ifndef AUTO_AIM__RMCS_EKF__RMCS_EKF_HPP
#define AUTO_AIM__RMCS_EKF__RMCS_EKF_HPP

#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <array>
#include <limits>
#include <optional>
#include <opencv2/core.hpp>
#include <vector>

namespace rmcs_ekf
{
constexpr double kPitch = 15 * CV_PI / 180;
constexpr double kInitialRadius = 0.2;
constexpr double kLightbarHeight = 0.056;
constexpr double kSmallArmorWidth = 0.135;

// 车心位置、速度、0 号板相位、角速度、两组半径及高度差
using StateVector = Eigen::Matrix<double, 11, 1>;
using Covariance = Eigen::Matrix<double, 11, 11>;
using Measurement = Eigen::Matrix<double, 8, 1>;

struct State
{
  double x, y, z;
  double vx, vy, vz;
  double rotation_angle, rotation_speed;
  double radius_forward, radius_lateral, height_lateral;
};

struct CameraFeature
{
  cv::Matx33d camera_matrix;
  cv::Vec<double, 5> distort_coeff;
  Eigen::Matrix3d R_camera2world;  // OpenCV 光学坐标系到世界系
  Eigen::Vector3d translation;     // 相机光心的世界坐标
};

struct Armor2d
{
  int id;  // 本帧原始检测编号
  cv::Point2f tl, tr, br, bl;
  Measurement pixels() const;
};

struct Armor3d
{
  int id;
  Eigen::Vector3d translation;
  Eigen::Quaterniond orientation;
};

struct Config
{
  double init_max_rms_px = 8;
  double noise_observation = 40;  // 单个像素坐标的方差
  double q_accel_xy = 30, q_accel_z = 6, q_alpha = 3600;
  double q_speed = 0;  // 水平速度相对变化的方差率，1/s
  double association_gap_px = 2;
  double nis_limit = 8;
  int geometry_frames = 5;
  double geometry_confirm_s = 0.04;
  double geometry_radius_std = 0.02, geometry_height_std = 0.01;
  double max_speed = 5, max_vertical_speed = 1;
  double diverge_cov = 150;
  StateVector initial_variance =
    (StateVector() << .04, .04, .01, .04, .04, .0001, .1, 144, .0009, .0009, .0009).finished();
};

Config load_config(const YAML::Node & node);
State state_components(const StateVector & x);
StateVector extrapolate(const StateVector & x, double dt);
Armor3d armor_pose(const StateVector & x, int id);
std::array<Armor3d, 4> armor_poses(const StateVector & x);

enum class LightbarStatus
{
  skipped,
  accepted,
  nis
};

inline const char * to_string(LightbarStatus status)
{
  constexpr const char * names[] = {"skipped", "accepted", "nis"};
  return names[static_cast<int>(status)];
}

struct LightbarUpdate
{
  LightbarStatus status = LightbarStatus::skipped;
  Eigen::Vector4d residual = Eigen::Vector4d::Zero();
  // 同板左右灯条共享八维 NIS，残差单独记录。
  double nis = std::numeric_limits<double>::quiet_NaN();
};

struct UpdateReport
{
  std::array<int, 4> observation_id{-1, -1, -1, -1};
  std::array<int, 4> candidate_count{};  // 0 无可用，1 已匹配，2 有竞争观测
  std::array<LightbarUpdate, 8> bars{};
  bool ambiguous = false;
  bool nis_active = false;
  // 当帧未入滤的单板与上一帧延迟生效的单板分开记账。
  int held_slot = -1;
  int applied_slot = -1;
  int accepted() const;
  int rejected() const;
  bool complete(int id) const;
};

class RobotModel
{
public:
  explicit RobotModel(const Config & config = Config{});

  void reset(const StateVector & initial, const CameraFeature & camera);
  UpdateReport step(double dt, const std::vector<Armor2d> & armors, const CameraFeature & camera);
  const StateVector & state() const { return x_; }
  const Covariance & covariance() const { return P_; }
  const std::array<bool, 2> & geometry_ready() const { return ready_; }
  int last_id() const { return last_id_; }
  double nis_limit() const { return config_.nis_limit; }
  int updates() const { return updates_; }
  bool converged() const;
  bool diverged() const;

private:
  struct Geometry
  {
    int count = 0;
    double first = 0, last = 0;
  };

  struct HeldPlate
  {
    int id;
    Measurement residual;
    Eigen::Matrix<double, 8, 11> H;
    double dt;
  };

  std::optional<HeldPlate> held_;
  Config config_;
  StateVector x_ = StateVector::Zero();
  Covariance P_ = Covariance::Zero();
  double previous_dt_ = 0, interval_variance_ = 0, interval_weight_ = 0;
  int last_id_ = 0;
  int updates_ = 0;
  double elapsed_ = 0;
  std::array<Geometry, 2> geometry_{};
  std::array<bool, 2> ready_{};

  bool supported(
    double dt, const std::vector<Armor2d> & armors, const CameraFeature & camera) const;
  void predict(double dt);
  void correct(const Eigen::MatrixXd & H, const Eigen::VectorXd & residual);
  void confirm_geometry(const std::array<bool, 2> & good);
};
}  // namespace rmcs_ekf

#endif  // AUTO_AIM__RMCS_EKF__RMCS_EKF_HPP
