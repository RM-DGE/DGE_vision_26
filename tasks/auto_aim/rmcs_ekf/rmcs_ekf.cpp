#include "rmcs_ekf.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "association.hpp"

namespace rmcs_ekf
{
Config load_config(const YAML::Node & node)
{
  Config c;
  c.init_max_rms_px = node["init_max_rms_px"].as<double>();
  c.noise_observation = node["noise_observation"].as<double>();
  c.q_accel_xy = node["q_accel_xy"].as<double>();
  c.q_accel_z = node["q_accel_z"].as<double>();
  c.q_alpha = node["q_alpha"].as<double>();
  c.association_gap_px = node["association_gap_px"].as<double>();
  c.nis_limit = node["nis_limit"].as<double>();
  c.geometry_frames = node["geometry_frames"].as<int>();
  c.geometry_confirm_s = node["geometry_confirm_s"].as<double>();
  c.geometry_radius_std = node["geometry_radius_std"].as<double>();
  c.geometry_height_std = node["geometry_height_std"].as<double>();
  c.max_speed = node["max_speed"].as<double>();
  c.max_vertical_speed = node["max_vertical_speed"].as<double>();
  c.diverge_cov = node["diverge_cov"].as<double>();
  const auto variance = node["initial_variance"].as<std::array<double, 11>>();
  c.initial_variance = Eigen::Map<const StateVector>(variance.data());
  return c;
}

State state_components(const StateVector & x)
{
  return {x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], x[8], x[9], x[10]};
}

StateVector extrapolate(const StateVector & x, double dt)
{
  StateVector next = x;
  next.head<3>() += dt * x.segment<3>(3);
  next[6] = std::remainder(x[6] + dt * x[7], 2 * CV_PI);
  return next;
}

int UpdateReport::accepted() const
{
  return std::count_if(bars.begin(), bars.end(), [](const auto & bar) {
    return bar.status == LightbarStatus::accepted;
  });
}

int UpdateReport::rejected() const
{
  return std::count_if(bars.begin(), bars.end(), [](const auto & bar) {
    return bar.status != LightbarStatus::skipped && bar.status != LightbarStatus::accepted;
  });
}

bool UpdateReport::complete(int id) const
{
  return bars[2 * id].status == LightbarStatus::accepted &&
         bars[2 * id + 1].status == LightbarStatus::accepted;
}

RobotModel::RobotModel(const Config & config) : config_(config)
{
  if (
    !(config.noise_observation > 0 && config.nis_limit > 0 &&
      (config.initial_variance.array() > 0).all()) ||
    !config.initial_variance.allFinite() || !std::isfinite(config.noise_observation))
    throw std::invalid_argument("invalid EKF variance or NIS threshold");
  for (double q : {config.q_accel_xy, config.q_accel_z, config.q_alpha})
    if (!std::isfinite(q) || q < 0) throw std::invalid_argument("invalid process noise");
}

void RobotModel::reset(const StateVector & initial, const CameraFeature & camera)
{
  x_ = initial;
  last_id_ = 0;
  updates_ = 0;
  elapsed_ = previous_dt_ = interval_variance_ = 0;
  geometry_ = {};
  ready_ = {};

  // 从首板中心变换到车心，保留车心与相位、半径的相关性。
  const double c = std::cos(x_[6]), s = std::sin(x_[6]);
  Covariance J = Covariance::Identity();
  J(0, 6) = x_[8] * s;
  J(1, 6) = -x_[8] * c;
  J(0, 8) = -c;
  J(1, 8) = -s;
  P_ = J * config_.initial_variance.asDiagonal() * J.transpose();

  // 初始均值来自单板 PnP。首帧像素只约束初始协方差。
  const Projector projector(camera);
  const auto plate = project_plate(projector, armor_pose(x_, 0), x_).value();
  correct(plate.H, Measurement::Zero(), 0);
}

void RobotModel::predict(double dt)
{
  elapsed_ += dt;
  x_ = extrapolate(x_, dt);
  Covariance F = Covariance::Identity();
  Covariance Q = Covariance::Zero();
  const auto axis = [&](int p, int v, double q) {
    F(p, v) = dt;
    const double g = .5 * dt * dt;
    Q(p, p) = q * g * g;
    Q(p, v) = Q(v, p) = q * g * dt;
    Q(v, v) = q * dt * dt;
  };
  axis(0, 3, config_.q_accel_xy);
  axis(1, 4, config_.q_accel_xy);
  axis(2, 5, config_.q_accel_z);
  axis(6, 7, config_.q_alpha);
  P_ = F * P_ * F.transpose() + Q;

  // 保留接收时间。以相邻间隔差的均方估计采样间隔波动。
  if (previous_dt_ > 0) {
    const double delta = dt - previous_dt_;
    interval_variance_ += .2 * (delta * delta - interval_variance_);
  }
  previous_dt_ = dt;
}

UpdateReport RobotModel::step(
  double dt, const std::vector<Armor2d> & armors, const CameraFeature & camera)
{
  predict(dt);
  UpdateReport report;
  report.nis_active = true;
  const Projector projector(camera);
  const double phase_variance = interval_variance_ * (x_[7] * x_[7] + P_(7, 7));
  Covariance prior = P_;
  prior(6, 6) += phase_variance;
  const auto matches = associate_armors(x_, prior, projector, armors, config_, report);
  if (matches.empty()) return report;

  const int n = 8 * static_cast<int>(matches.size());
  Eigen::MatrixXd H(n, 11);
  Eigen::VectorXd residual(n);
  std::array<bool, 2> good{};
  int row = 0;
  for (const auto & match : matches) {
    H.middleRows<8>(row) = match.H;
    residual.segment<8>(row) = match.residual;
    good[match.id % 2] = match.residual.squaredNorm() <= 16 * config_.noise_observation;
    row += 8;
  }
  correct(H, residual, phase_variance);
  last_id_ = matches.front().id;
  ++updates_;
  learn_geometry(good);
  return report;
}

void RobotModel::correct(
  const Eigen::MatrixXd & H, const Eigen::VectorXd & residual, double phase_variance)
{
  // 一帧共享同一个相位误差，双板之间也保留它的协方差。
  Eigen::MatrixXd R = phase_variance * H.col(6) * H.col(6).transpose();
  R.diagonal().array() += config_.noise_observation;
  const Eigen::MatrixXd S = H * P_ * H.transpose() + R;
  const Eigen::MatrixXd K = S.llt().solve(H * P_).transpose();
  x_ += K * residual;
  x_[6] = std::remainder(x_[6], 2 * CV_PI);
  const Covariance A = Covariance::Identity() - K * H;
  const Covariance posterior = A * P_ * A.transpose() + K * R * K.transpose();
  P_ = .5 * (posterior + posterior.transpose());
}

void RobotModel::learn_geometry(const std::array<bool, 2> & good)
{
  for (int g = 0; g < 2; ++g) {
    if (ready_[g]) continue;
    auto & group = geometry_[g];
    if (elapsed_ - group.last > .5) group = {};
    if (!good[g]) continue;
    if (group.count == 0) group.first = elapsed_;
    ++group.count;
    group.last = elapsed_;
  }
  // 两个高度的观测共同约束 z 和高度差。
  if (!geometry_[0].count || !geometry_[1].count) return;
  for (int g = 0; g < 2; ++g) {
    const auto & group = geometry_[g];
    if (
      good[g] && group.count >= config_.geometry_frames &&
      group.last - group.first >= config_.geometry_confirm_s &&
      std::sqrt(P_(8 + g, 8 + g)) <= config_.geometry_radius_std &&
      (g == 0 || std::sqrt(P_(10, 10)) <= config_.geometry_height_std))
      ready_[g] = true;
  }
}

bool RobotModel::converged() const
{
  return updates_ >= 10 && elapsed_ >= .1 && P_(0, 0) <= .04 && P_(1, 1) <= .04 && P_(3, 3) <= 1 &&
         P_(4, 4) <= 1 && P_(7, 7) <= 1;
}

bool RobotModel::diverged() const
{
  return !x_.allFinite() || !P_.allFinite() || x_[8] <= .05 || x_[8] >= .5 || x_[9] <= .05 ||
         x_[9] >= .5 || P_(0, 0) > config_.diverge_cov || P_(1, 1) > config_.diverge_cov ||
         x_.head<2>().cwiseAbs().maxCoeff() > 15 || std::abs(x_[2]) > 2 ||
         x_.segment<2>(3).cwiseAbs().maxCoeff() > config_.max_speed ||
         std::abs(x_[5]) > config_.max_vertical_speed;
}
}  // namespace rmcs_ekf
