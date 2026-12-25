// Fixed-input algorithm checks; no camera, serial port or simulator is required.
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <stdexcept>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/rmcs_ekf/projection.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/tracker.hpp"

namespace
{
void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}
rmcs_ekf::CameraFeature camera()
{
  rmcs_ekf::CameraFeature c;
  c.camera_matrix = {1300, 0, 720, 0, 1300, 540, 0, 0, 1};
  c.distort_coeff = {0, 0, 0, 0, 0};
  c.R_camera2world << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  c.translation.setZero();
  return c;
}
std::vector<rmcs_ekf::Armor2d> observe(const rmcs_ekf::StateVector & truth)
{
  std::vector<rmcs_ekf::Armor2d> result;
  const rmcs_ekf::Projector projector(camera());
  for (const auto & plate : rmcs_ekf::armor_poses(truth)) {
    const auto ray = plate.orientation.conjugate() * (-plate.translation);
    if (-ray.x() <= std::cos(65 * CV_PI / 180) * ray.norm()) continue;
    const auto l = projector.project(truth, plate, false);
    const auto r = projector.project(truth, plate, true);
    require(l && r, "fixture projects a complete plate");
    result.push_back(
      {plate.id,
       {float(l->value[0]), float(l->value[1])},
       {float(r->value[0]), float(r->value[1])},
       {float(r->value[2]), float(r->value[3])},
       {float(l->value[2]), float(l->value[3])}});
  }
  return result;
}

rmcs_ekf::StateVector car(double distance, double yaw)
{
  rmcs_ekf::StateVector x;
  x << distance, 0, 0, 0, 0, 0, yaw, 0, .25, .26, .08;
  return x;
}

void observation_geometry()
{
  const std::vector<cv::Point2f> corners{{2, 3}, {10, 3}, {10, 8}, {2, 8}};
  auto_aim::Armor a(9, 1.f, {2, 3, 8, 5}, corners, {100, 50});
  require(a.valid_corners() && a.center == cv::Point2f(106, 55.5), "ROI center in full image");
  require(a.box.tl() == cv::Point(102, 53), "ROI box must use the same reference as its corners");
  a.points[0].x += 2;
  a.update_geometry();
  require(a.center == cv::Point2f(106.5, 55.5), "refined center uses current corners");
  a.set_center_norm({640, 360});
  require(
    cv::norm(a.center_norm - cv::Point2f(106.5f / 640, 55.5f / 360)) < 1e-6,
    "normalized center uses full image size");
  auto shuffled = std::vector<cv::Point2f>{corners[3], corners[0], corners[2], corners[1]};
  auto_aim::sort_keypoints(shuffled);
  require(shuffled == corners, "unordered model corners use image order");
  std::swap(a.points[1], a.points[3]);
  require(!a.valid_corners(), "reversed order must not be silently exchanged");
  a.points = {{2, 3}, {10, 3}, {2, 8}, {10, 8}};
  require(!a.valid_corners(), "self-intersection");
  a.points = {{2, 3}, {10, 3}, {10, 8}, {2, 3}};
  a.update_geometry();
  require(!a.valid_corners() && std::isfinite(a.side_ratio), "zero-length bar");
  a.points = {{2, 3}, {3, 3}, {3, 8}, {2, 8}};
  require(a.valid_corners(), "one-pixel-wide plate");
}

void projection_jacobian()
{
  auto c = camera();
  c.distort_coeff = {-.12, .08, .003, -.004, .01};
  c.R_camera2world = Eigen::AngleAxisd(.12, Eigen::Vector3d::UnitZ()) *
                     Eigen::AngleAxisd(-.06, Eigen::Vector3d::UnitY()) * c.R_camera2world;
  c.translation = {.1, -.02, .14};
  const auto x = car(3.6, -2.52);
  constexpr double eps = 1e-6;
  for (double horizontal : {-.12, .3}) {
    c.distort_coeff[0] = horizontal;
    const rmcs_ekf::Projector projector(c);
    for (int id = 0; id < 4; ++id) {
      for (bool right : {false, true}) {
        const auto project = [&](const rmcs_ekf::StateVector & state) {
          return projector.project(state, rmcs_ekf::armor_pose(state, id), right).value();
        };
        const auto p = project(x);
        for (int j = 0; j < x.size(); ++j) {
          auto plus = x, minus = x;
          plus[j] += eps;
          minus[j] -= eps;
          const Eigen::Vector4d numeric = (project(plus).value - project(minus).value) / (2 * eps);
          require(
            (numeric - p.jacobian.col(j)).cwiseAbs().maxCoeff() < 1e-5,
            "distorted projection Jacobian must match central differences");
        }
      }
    }
  }
}

void vertical_motion()
{
  rmcs_ekf::RobotModel model;
  auto x = car(2.5, CV_PI);
  x[2] = -.22;
  x[8] = x[9] = .2;
  x[10] = 0;
  model.reset(x, camera());
  double max_depth = 0.;
  for (int i = 1; i <= 120; ++i) {
    x[2] = -.22 + .04 * std::sin(5.5 * i / 30.);
    const auto report = model.step(1. / 30, observe(x), camera());
    require(report.complete(0), "a visible oscillating plate should update");
    const auto future = rmcs_ekf::extrapolate(model.state(), .1);
    max_depth =
      std::max(max_depth, std::abs(rmcs_ekf::armor_pose(future, 0).translation.x() - 2.3));
  }
  require(max_depth < .1, "vertical displacement must not turn into a large range excursion");
}

void isolated_shift()
{
  rmcs_ekf::RobotModel model;
  const auto x = car(2.5, CV_PI);
  model.reset(x, camera());
  auto obs = observe(x);
  for (int i = 0; i < 45; ++i) model.step(1. / 30, obs, camera());
  auto & a = obs.front();
  for (auto p : {&a.tl, &a.tr, &a.bl, &a.br}) p->x += 40;
  const auto report = model.step(1. / 30, obs, camera());
  require(report.accepted() == 0, "a sudden false translation must fail the plate gate");
  require(model.updates() == 45, "rejection does not update the filter");
  require(model.step(1. / 30, observe(x), camera()).complete(0), "normal observation recovers");
}

void initial_information()
{
  rmcs_ekf::RobotModel model;
  const auto x = car(2.5, CV_PI);
  model.reset(x, camera());
  const auto & P = model.covariance();
  const double board_y_variance = P(1, 1) + x[8] * x[8] * P(6, 6) - 2 * x[8] * P(1, 6);
  require(
    board_y_variance < .001 && P(7, 7) > 50,
    "first image constrains the observed plate, but not the unknown angular rate");
}

void temporal_support()
{
  const auto x = car(2.5, CV_PI);
  auto shifted = [&](float dx) {
    auto a = observe(x);
    for (auto p : {&a[0].tl, &a[0].tr, &a[0].bl, &a[0].br}) p->x += dx;
    return a;
  };
  rmcs_ekf::RobotModel model;
  model.reset(x, camera());
  for (int i = 0; i < 45; ++i) model.step(1. / 30, observe(x), camera());
  auto isolated = model;
  auto reverse = model;
  reverse.step(1. / 30, shifted(40), camera());
  require(
    reverse.step(1. / 30, shifted(-80), camera()).applied_slot < 0,
    "opposite displacement does not confirm the previous measurement");
  const auto wait = model.step(1. / 30, shifted(40), camera());
  require(wait.held_slot == 0 && !wait.accepted(), "do not retroactively change first output");
  const auto motion = model.step(1. / 30, shifted(80), camera());
  require(motion.applied_slot == 0, "sustained displacement confirms the previous observation");
  isolated.step(1. / 30, shifted(40), camera());
  const auto clean = isolated.step(1. / 30, observe(x), camera());
  require(clean.applied_slot < 0 && isolated.updates() == 46, "one impulse must be discarded");
  isolated.step(1. / 30, shifted(40), camera());
  isolated.step(1. / 30, {}, camera());
  require(isolated.step(1. / 30, shifted(80), camera()).applied_slot < 0, "hold lasts one frame");
  isolated.reset(x, camera());
  require(isolated.step(1. / 30, shifted(80), camera()).applied_slot < 0, "reset clears hold");
}

void competing_plates()
{
  const auto x = car(5, -3 * CV_PI / 4);
  const auto obs = observe(x);
  auto a = obs.at(0), b = obs.at(1);
  a.id = 6;
  b.id = 7;
  for (auto p : {&a.tl, &a.bl, &a.tr, &a.br}) p->x += 1;
  for (auto p : {&b.tl, &b.bl, &b.tr, &b.br}) p->x += 2;
  rmcs_ekf::RobotModel model;
  model.reset(x, camera());
  const auto none = model.step(.01, {obs[0], obs[1], a, b}, camera());
  require(
    none.ambiguous && none.accepted() == 0 && none.rejected() == 0,
    "near-tied detections must not be assigned arbitrarily");
  const auto both = model.step(.01, {obs[1], obs[0]}, camera());
  require(
    !both.ambiguous && both.complete(0) && both.complete(3) &&
      both.observation_id[0] == obs[0].id && both.observation_id[3] == obs[1].id,
    "reordering adjacent observations must preserve their identities");
  require(model.updates() == 1, "two adjacent plates contribute a single joint update");
  const auto one = model.step(.01, {obs[1]}, camera());
  require(one.complete(3) && one.accepted() == 2, "one observation can update only one plate");
}

void shared_lightbar()
{
  // 模拟相邻板共用一根灯条，不能重复使用。
  const auto x = car(8, -3 * CV_PI / 4);
  const auto obs = observe(x);
  auto a = obs.at(0);
  const auto & b = obs.at(1);
  a.tl = b.tr;
  a.bl = b.br;
  rmcs_ekf::Config config;
  config.nis_limit = 1e4;
  rmcs_ekf::RobotModel model(config);
  model.reset(x, camera());
  const auto uncertain = model.step(.01, {a, b}, camera());
  require(
    uncertain.complete(3) && !uncertain.complete(0) && uncertain.accepted() == 2,
    "a shared lightbar may contribute only one full plate at initialization");

  const auto clean = model.step(.01, obs, camera());
  require(clean.complete(0) && clean.complete(3), "both independent plates must update");
  const auto conflict = model.step(.01, {a, b}, camera());
  require(
    conflict.candidate_count[0] == 0 && conflict.candidate_count[3] == 1 &&
      conflict.observation_id[0] < 0 && conflict.observation_id[3] == b.id &&
      conflict.complete(3) && conflict.accepted() == 2,
    "two candidates sharing a lightbar cannot be used as separate measurements");
}

void shared_plate()
{
  const auto x = car(5, -3 * CV_PI / 4);
  rmcs_ekf::RobotModel model;
  model.reset(x, camera());
  auto plates = observe(x);
  require(plates.size() == 2, "fixture sees adjacent plates 0 and 3");
  auto left = plates[1], right = plates[1];
  for (auto p : {&left.tl, &left.tr, &left.br, &left.bl}) p->x -= 3;
  for (auto p : {&right.tl, &right.tr, &right.br, &right.bl}) p->x += 3;
  right.id = 4;
  const auto result = model.step(.01, {plates[0], left, right}, camera());
  require(
    result.ambiguous && result.accepted() == 2 && result.observation_id[0] == 0 &&
      result.observation_id[3] < 0,
    "an ambiguous second plate must not suppress the shared pair");
}

void visibility_limit()
{
  const rmcs_ekf::Projector projector(camera());
  const auto x = car(2.5, CV_PI);
  require(projector.front_facing(rmcs_ekf::armor_pose(x, 0)), "front plate must be visible");
  require(!projector.front_facing(rmcs_ekf::armor_pose(x, 2)), "opposite plate must be hidden");
}

void late_geometry()
{
  rmcs_ekf::Config cfg;
  cfg.noise_observation = 100;
  rmcs_ekf::RobotModel model(cfg);
  auto truth = car(2.5, CV_PI);
  auto initial = car(2.45, CV_PI);
  initial[8] = initial[9] = .2;
  initial[10] = 0;
  model.reset(initial, camera());
  for (int i = 0; i < 60; ++i) model.step(.01, observe(truth), camera());
  require(!model.geometry_ready()[1], "one visible plate cannot determine the other height");
  std::set<int> learned;
  for (int i = 0; i < 300; ++i) {
    truth[6] += .05;
    truth[7] = 5;
    const auto report = model.step(.01, observe(truth), camera());
    for (int p = 0; p < 4; ++p)
      if (report.observation_id[p] >= 0) learned.insert(p);
    require(model.covariance().allFinite(), "finite covariance");
    Eigen::LLT<rmcs_ekf::Covariance> factor(model.covariance());
    require(factor.info() == Eigen::Success, "positive covariance");
  }
  require(learned.size() == 4, "late second group must associate");
  require(
    std::abs(std::abs(model.state()[10]) - .08) < .02,
    "late group height must learn with NIS enabled");
  require(
    model.geometry_ready()[0] && model.geometry_ready()[1],
    "both groups must finish geometry learning");
}
void lateral_stop()
{
  rmcs_ekf::Config config;
  config.q_speed = 10;
  for (double speed : {-3., 3.}) {
    rmcs_ekf::RobotModel model(config);
    auto x = car(2.5, CV_PI + std::copysign(.5, speed));
    x[1] = -.2 * speed;
    x[4] = speed;
    model.reset(x, camera());
    // 先匀速横移 200 ms，随后在 100 ms 内匀减速到零。车体朝向始终不变。
    for (int i = -11; i <= 18; ++i) {
      const double t = i / 60.;
      x[1] = speed * (t < 0 ? t : t < .1 ? t - 5 * t * t : .05);
      const auto report = model.step(1. / 60, observe(x), camera());
      require(report.accepted() > 0, "braking must not interrupt pixel updates");
      require(std::abs(model.state()[7]) < 2, "translation braking must not trigger spin");
    }
    require(std::abs(model.state()[4]) < .2, "lateral velocity settles after braking");
  }
}

void aim_switching(const std::string & config)
{
  for (double w : {1., -1., 5., -5., 10., -10.}) {
    auto_aim::Aimer aimer(config);
    const auto base = auto_aim::Target::synthetic(2.5, w, .25, .08);
    std::set<int> selected;
    const int steps = static_cast<int>(8 / (.01 * std::abs(w)));
    for (int i = 0; i < steps; ++i) {
      const auto t = base.at(.01 * i);
      const auto cmd = aimer.aim({t}, t.time(), 24.5, false);
      if (!cmd.control) continue;
      const auto aim = aimer.debug_aim_point.xyza;
      const double hit_dt = aimer.fire_plan().control_hit_dt;
      const auto plates = t.at(hit_dt).full();
      int best = -1;
      double distance = 1e9;
      for (const auto & p : plates)
        if ((p.translation - aim.head<3>()).norm() < distance) {
          distance = (p.translation - aim.head<3>()).norm();
          best = p.id;
        }
      require(aim.x() < 2.65, "aim must not follow a rear-facing plate");
      require(
        aimer.debug_aim_point.armor_id == best && distance < .02,
        "recorded aim plate must match predicted geometry");
      selected.insert(best);
    }
    require(selected.size() == 4, "aim must switch across all four plates in both directions");
    aimer.aim({}, base.time(), 24.5, false);
    require(!aimer.debug_aim_point.valid, "empty target must clear stale aim marker");
  }
}
std::string judge_override_config(const std::string & base, double judge_distance)
{
  auto yaml = YAML::LoadFile(base);
  yaml["judge_distance"] = judge_distance;
  const auto dir = std::filesystem::path("Testing/Temporary");
  std::filesystem::create_directories(dir);
  const auto path = dir / ("judge-override-" + std::filesystem::path(base).stem().string() + "-" +
                           std::to_string(static_cast<int>(judge_distance)) + ".yaml");
  std::ofstream file(path);
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file << yaml;
  return path.string();
}
void shooter_yaw_logic(const std::string & config)
{
  const auto yaml = YAML::LoadFile(config);
  const double first_tol = yaml["first_tolerance"].as<double>() / 57.3;
  const double near_tol = yaml["first_tolerance"].as<double>() / 57.3;
  const double far_tol = yaml["second_tolerance"].as<double>() / 57.3;
  const double judge_distance = yaml["judge_distance"].as<double>();
  const double near_x = std::max(.5, judge_distance - .5);
  const double far_x = judge_distance + 1.0;
  const auto tracked = [](double x, double omega) {
    auto target = auto_aim::Target::synthetic(x, omega, .25, .08);
    target.tracking = true;
    return target;
  };

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(near_x, 0.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a valid near aim");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, 99.0, -99.0}),
      "firing depends on yaw only, not pitch");
    require(
      std::abs(shooter.diagnostics().distance - near_x) < 1e-9 &&
        std::abs(shooter.diagnostics().judge_distance - judge_distance) < 1e-9,
      "distance diagnostics must expose the center horizontal distance used by judge_distance");
    require(
      std::abs(shooter.diagnostics().command_jump_limit - 2.0 * near_tol) < 1e-9,
      "normal command-jump diagnostics must expose twice the active tolerance");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw + .75 * near_tol, command.pitch, 0.0}),
      "near yaw error inside tolerance must allow firing");
    require(
      !shooter.shoot(command, aimer, {target}, {command.yaw + 1.25 * near_tol, command.pitch, 0.0}),
      "near yaw error outside tolerance must inhibit firing");
    require(
      std::string(shooter.diagnostics().reason) == "yaw_error",
      "yaw rejection must report its reason");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(far_x, 0.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a valid far aim");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "aligned far target must allow firing");
    require(
      !shooter.shoot(command, aimer, {target}, {command.yaw + 1.25 * far_tol, command.pitch, 0.0}),
      "far target must use the narrower second tolerance");
    require(
      std::abs(shooter.diagnostics().yaw_window - far_tol) < 1e-9,
      "far diagnostics must expose the active tolerance");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(near_x, 0.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a valid jump aim");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "first aligned command must allow firing");
    auto jump_in = command;
    jump_in.yaw += 1.5 * near_tol;
    require(
      shooter.shoot(jump_in, aimer, {target}, {jump_in.yaw, jump_in.pitch, 0.0}),
      "normal command change below two tolerances must allow firing");
    auto jump_out = jump_in;
    jump_out.yaw += 2.5 * near_tol;
    require(
      !shooter.shoot(jump_out, aimer, {target}, {jump_out.yaw, jump_out.pitch, 0.0}),
      "normal command jump above two tolerances must inhibit firing");
    require(
      std::string(shooter.diagnostics().reason) == "command_jump",
      "normal command jump must report its reason");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(far_x, 4.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a valid spin aim");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "aligned spin target must allow firing");
    require(
      std::abs(shooter.diagnostics().command_jump_limit - 18.0 / 57.3) < 1e-9,
      "spin command-jump diagnostics must expose the 18 degree guard for far targets");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw + 1.5 * far_tol, command.pitch, 0.0}),
      "spin mode must double the base tolerance");
    require(
      !shooter.shoot(command, aimer, {target}, {command.yaw - 2.25 * far_tol, command.pitch, 0.0}),
      "spin mode must keep the doubled tolerance as its yaw bound");
  }

  {
    auto_aim::Aimer aimer(config);
    const auto target = tracked(far_x, 4.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a spin jump aim");

    auto_aim::Shooter allowed_shooter(config);
    require(
      allowed_shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "aligned spin command must prime the jump check");
    auto small_jump = command;
    small_jump.yaw += 17.0 / 57.3;
    require(
      allowed_shooter.shoot(small_jump, aimer, {target}, {small_jump.yaw, small_jump.pitch, 0.0}),
      "spin command jump below 18 degrees must allow firing");

    auto_aim::Shooter blocked_shooter(config);
    require(
      blocked_shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "aligned spin command must prime the blocked jump check");
    auto large_jump = command;
    large_jump.yaw += 19.0 / 57.3;
    require(
      !blocked_shooter.shoot(large_jump, aimer, {target}, {large_jump.yaw, large_jump.pitch, 0.0}),
      "spin command jump at or above 18 degrees must inhibit firing");
    require(
      std::string(blocked_shooter.diagnostics().reason) == "command_jump",
      "spin command jump must report its reason");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(judge_override_config(config, 100.0));
    const auto target = tracked(far_x, 4.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(
      command.control && aimer.debug_aim_point.valid, "fixture creates a high-tolerance spin aim");
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "aligned near spin target must allow firing");
    const double spin_tolerance = first_tol * std::min(1.0 + 0.4 * (4.0 - 1.5), 2.0);
    const double expected_jump_limit = std::max(18.0 / 57.3, 2.0 * spin_tolerance);
    require(
      std::abs(shooter.diagnostics().command_jump_limit - expected_jump_limit) < 1e-9,
      "spin command-jump diagnostics must match max(18 degrees, twice tolerance)");

    auto allowed_jump = command;
    allowed_jump.yaw += 0.9 * expected_jump_limit;
    require(
      shooter.shoot(allowed_jump, aimer, {target}, {allowed_jump.yaw, allowed_jump.pitch, 0.0}),
      "a spin command change below the effective limit must allow firing");
    auto blocked_jump = allowed_jump;
    blocked_jump.yaw += 1.05 * expected_jump_limit;
    require(
      !shooter.shoot(blocked_jump, aimer, {target}, {blocked_jump.yaw, blocked_jump.pitch, 0.0}),
      "a spin command change above the effective limit must inhibit firing");
    require(
      std::string(shooter.diagnostics().reason) == "command_jump",
      "effective spin jump rejection must report command_jump");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(-far_x, 0.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a wrapped aim");
    require(
      !shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "the first command after a large bearing jump is inhibited");
    auto wrapped = command;
    wrapped.yaw -= 2.0 * CV_PI;
    require(
      shooter.shoot(wrapped, aimer, {target}, {wrapped.yaw, wrapped.pitch, 0.0}),
      "wrapped yaw and command change must not veto an aligned shot");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(near_x, 0.0);
    const io::Command command{true, false, 0.0, 0.0};
    require(
      !shooter.shoot(command, aimer, {target}, {0.0, 0.0, 0.0}),
      "missing valid aim must inhibit firing");
    require(
      std::string(shooter.diagnostics().reason) == "disabled_or_invalid_plan",
      "invalid plan must report its reason");
    const auto aim = aimer.aim({target}, target.time(), 24.5, false);
    require(
      aim.control && aimer.debug_aim_point.valid, "fixture creates a valid invalid-check aim");
    require(
      !shooter.shoot(command, aimer, {}, {0.0, 0.0, 0.0}), "empty targets must inhibit firing");
    require(
      !shooter.shoot(
        io::Command{false, false, aim.yaw, aim.pitch}, aimer, {target}, {aim.yaw, aim.pitch, 0.0}),
      "disabled control must inhibit firing");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    auto target = tracked(near_x, 0.0);
    target.tracking = false;
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(
      command.control && aimer.debug_aim_point.valid,
      "fixture creates a valid aim for the unconfirmed target");
    require(
      !shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "an unconfirmed target must inhibit firing even with aligned yaw");
    require(
      std::string(shooter.diagnostics().reason) == "not_tracking",
      "unconfirmed target must report not_tracking");
    target.tracking = true;
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "the same aligned command must allow firing after tracking is confirmed");
  }

  {
    auto_aim::Aimer aimer(config);
    auto_aim::Shooter shooter(config);
    const auto target = tracked(near_x, 0.0);
    const auto command = aimer.aim({target}, target.time(), 24.5, false);
    require(command.control && aimer.debug_aim_point.valid, "fixture creates a reset aim");
    auto stale = command;
    stale.yaw += 0.2;
    require(
      !shooter.shoot(stale, aimer, {target}, {stale.yaw, stale.pitch, 0.0}),
      "the intentionally blocked command must still become Shooter's previous command");
    shooter.reset();
    require(
      shooter.shoot(command, aimer, {target}, {command.yaw, command.pitch, 0.0}),
      "reset must clear stale history before a new command after a bypass");
    require(
      std::string(shooter.diagnostics().reason) == "allowed",
      "a command after reset must be evaluated against the reset history");
  }
}
std::string tracker_config(
  const std::string & base, int confirmations, int missing, bool nis_case = false)
{
  auto yaml = YAML::LoadFile(base);
  yaml["min_detect_count"] = confirmations;
  yaml["max_temp_lost_count"] = missing;
  if (nis_case) {
    yaml["ekf"]["noise_observation"] = 1.;
  }
  const auto dir = std::filesystem::path("Testing/Temporary");
  std::filesystem::create_directories(dir);
  const auto path = dir / ("tracker-" + std::filesystem::path(base).stem().string() + "-" +
                           std::to_string(confirmations) + "-" + std::to_string(missing) +
                           (nis_case ? "-nis.yaml" : ".yaml"));
  std::ofstream file(path);
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file << yaml;
  return path.string();
}
auto_aim::Armor tracker_armor(
  const auto_aim::Solver & solver, const std::string & config,
  const rmcs_ekf::StateVector & x = car(2.5, CV_PI - .2), int id = 0)
{
  const auto c = solver.camera_feature();
  const rmcs_ekf::Projector projector(c);
  const auto plate = rmcs_ekf::armor_pose(x, id);
  const auto left = projector.project(x, plate, false);
  const auto right = projector.project(x, plate, true);
  require(left.has_value() && right.has_value(), "lifecycle fixture projects");
  auto_aim::Armor armor(
    9, 1.f, cv::Rect{},
    {{float(left->value[0]), float(left->value[1])},
     {float(right->value[0]), float(right->value[1])},
     {float(right->value[2]), float(right->value[3])},
     {float(left->value[2]), float(left->value[3])}});
  armor.color = YAML::LoadFile(config)["enemy_color"].as<std::string>() == "red" ? auto_aim::red
                                                                                 : auto_aim::blue;
  return armor;
}
struct TrackerCase
{
  std::string config;
  auto_aim::Solver solver;
  auto_aim::Tracker tracker;
  auto_aim::Armor armor;
  bool omni;
  std::chrono::steady_clock::time_point time{std::chrono::seconds(10)};
  TrackerCase(
    const std::string & base, int confirmations, int missing, bool use_omni = false,
    bool nis_case = false)
  : config(tracker_config(base, confirmations, missing, nis_case)),
    solver(config),
    tracker(config, solver),
    armor(tracker_armor(solver, config)),
    omni(use_omni)
  {
  }
  std::list<auto_aim::Target> step(
    std::list<auto_aim::Armor> observations, int ms = 10,
    const std::vector<omniperception::DetectionResult> & queue = {})
  {
    time += std::chrono::milliseconds(ms);
    if (omni) return std::get<1>(tracker.track(queue, observations, time));
    return tracker.track(observations, time);
  }
  void warm()
  {
    for (int i = 0; i < 50; ++i) step({armor});
    require(tracker.state() == "tracking", "fixture becomes tracked");
  }
  auto_aim::Armor unmatched() const
  {
    auto shifted = armor;
    for (auto & p : shifted.points) p.x += 500;
    shifted.center.x += 500;
    return shifted;
  }
};
void two_observed_plates(const std::string & config)
{
  TrackerCase f(config, 1, 2);
  auto x = car(2.5, .75 * CV_PI);
  x[8] = x[9] = rmcs_ekf::kInitialRadius;
  x[10] = 0;
  const auto first = tracker_armor(f.solver, config, x, 0);
  const auto next = tracker_armor(f.solver, config, x, 1);
  f.step({first});
  const auto both = f.step({first, next});
  require(f.tracker.frame().update.accepted() == 4 && !both.empty(), "two accepted plates");
  const auto & target = both.front();
  require(
    target.plate_available(0) && target.plate_available(1) && !target.plate_available(2) &&
      !target.plate_available(3),
    "both observed plates are available before geometry confirmation");
  const auto one = f.step({first});
  require(
    !one.empty() && !one.front().plate_available(1),
    "observations must not leak into later frames");
}

void observation_indices(const std::string & config)
{
  TrackerCase f(config, 1, 2);
  auto friend_armor = f.armor;
  friend_armor.color = f.armor.color == auto_aim::red ? auto_aim::blue : auto_aim::red;
  auto off_center = f.unmatched();
  off_center.center_norm = {.9f, .9f};
  f.armor.center_norm = {.5f, .5f};
  f.step({friend_armor, off_center, f.armor});
  require(
    f.tracker.frame().status == auto_aim::FrameStatus::initialized &&
      f.tracker.frame().update.observation_id[0] == 2,
    "initial plate zero must identify its source before filtering and sorting");
  f.step({off_center, friend_armor, f.armor});
  const auto & update = f.tracker.frame().update;
  require(
    update.complete(0) && update.observation_id[0] == 2, "match keeps original detector index");
}

void camera_calibration(const std::string & config)
{
  auto_aim::Solver solver(config);
  const Eigen::Quaterniond q(Eigen::AngleAxisd(.05, Eigen::Vector3d::UnitY()));
  solver.set_R_gimbal2world(q);
  const auto c = solver.camera_feature();
  auto x = car(3., CV_PI - .25);
  const auto pose = rmcs_ekf::armor_pose(x, 0);
  const auto corners =
    solver.reproject_armor(pose.translation, x[6] + CV_PI, auto_aim::small, auto_aim::three);
  const rmcs_ekf::Projector projector(c);
  const auto left = projector.project(x, pose, false).value();
  const auto right = projector.project(x, pose, true).value();
  const auto z = rmcs_ekf::Armor2d{0, corners[0], corners[1], corners[2], corners[3]}.pixels();
  require(
    (z.head<4>() - left.value).norm() < .001 && (z.tail<4>() - right.value).norm() < .001,
    "small plate projection agrees with OpenCV for the installed calibration");
  auto_aim::Armor a(0, 3, 1.f, {}, corners);
  const auto initial = solver.solve(a);
  require(
    initial && a.pose_valid && a.pose_rms_px < .001 &&
      (rmcs_ekf::armor_pose(*initial, 0).translation - pose.translation).norm() < .001,
    "constrained pose initializes small plate zero");
  a.type = auto_aim::big;
  require(!solver.solve(a) && !a.four_plate(), "only a small plate may start a four-plate track");
}

void shooting_lifecycle(const std::string & config, bool omni)
{
  TrackerCase f(config, 3, 1, omni);
  auto_aim::Aimer aimer(config);
  auto_aim::Shooter shooter(config);
  const auto check = [&](bool observed, const std::string & state) {
    std::list<auto_aim::Armor> measurements;
    if (observed) measurements.push_back(f.armor);
    const auto targets = f.step(measurements);
    require(f.tracker.state() == state, "unexpected tracker state");
    require(targets.empty() == (state == "lost"), "targets must follow tracker visibility");
    if (!targets.empty())
      require(
        targets.front().tracking == (state == "tracking"),
        "Target::tracking must match the tracker confirmation state");

    const auto cmd = aimer.aim(targets, f.time, 24.5, false);
    require(cmd.control == (state != "lost"), "preserve control through temporary loss");
    const bool allowed = shooter.shoot(cmd, aimer, targets, {cmd.yaw, cmd.pitch, 0.0});
    require(allowed == (state == "tracking"), ("aligned command in " + state).c_str());
    if (state == "detecting" || state == "temp_lost")
      require(
        std::string(shooter.diagnostics().reason) == "not_tracking",
        "detecting or temporarily lost target must report not_tracking");
  };
  check(true, "detecting");
  check(true, "detecting");
  check(true, "tracking");
  check(false, "temp_lost");
  check(true, "tracking");
  check(false, "temp_lost");
  check(false, "lost");
  check(true, "detecting");
}

void tracking_pixels(const std::string & config)
{
  TrackerCase f(config, 1, 3);
  f.step({f.armor});
  std::list<auto_aim::Armor> observations{f.armor};
  f.time += std::chrono::milliseconds(10);
  const auto targets = f.tracker.track(observations, f.time);
  require(!targets.empty(), "valid tracking measurement");
  require(observations.front().pose_status == "not_solved", "tracking must not invoke PnP");
  const auto x = f.tracker.model().state();
  const auto P = f.tracker.model().covariance();
  f.solver.prepare_display(observations);
  require(observations.front().pose_valid, "requested display must have a pose");
  const auto previous = targets.front().at(-.01);
  require(
    previous.time() < targets.front().time() && targets.front().time() == f.time &&
      x == f.tracker.model().state() && P == f.tracker.model().covariance(),
    "display and extrapolation must preserve the filter and the snapshot");
}

void ignored_frame(const std::string & config)
{
  TrackerCase f(config, 1, 0);
  f.warm();
  const auto ignored = f.step({}, 0);
  require(
    ignored.empty() && f.tracker.frame().status == auto_aim::FrameStatus::ignored &&
      f.tracker.frame().update.accepted() == 0,
    "an ignored timestamp cannot report the previous frame's two accepted bars");
  require(f.step({}).empty(), "the next real empty frame consumes the zero allowance");
}

void target_lifecycle(const std::string & config, int missing, int ms, bool omni)
{
  TrackerCase f(config, 5, missing, omni);
  f.warm();
  const auto first_id = f.tracker.track_id();
  for (int i = 0; i < missing; ++i)
    require(!f.step({}, ms).empty(), "must retain through the configured missing-frame allowance");
  require(f.tracker.state() == "temp_lost", "missing observations enter temp_lost");
  require(
    f.step({}, ms).empty() && f.tracker.state() == "lost",
    "configured missing frames must expire the Target");
  const auto targets = f.step({f.armor});
  require(
    !targets.empty() && f.tracker.track_id() == first_id + 1,
    "reacquisition must create a new Target");
  require(f.tracker.frame().status == auto_aim::FrameStatus::initialized, "fresh initialization");
  const auto & next = targets.front();
  require(
    f.tracker.model().updates() == 0 && !next.geometry_ready(0) && !next.geometry_ready(1),
    "new Target starts fresh update and geometry confirmation");
  require(
    next.state().rotation_speed == 0 && next.state().vx == 0,
    "reacquisition must reset the fitted geometry");
}
void confirmation_and_partial_updates(const std::string & config)
{
  TrackerCase f(config, 5, 15);
  f.step({f.armor});
  f.step({f.armor});
  const auto first_id = f.tracker.track_id();
  f.step({});
  require(f.tracker.state() == "lost", "interrupted confirmation ends the provisional track");
  for (int i = 0; i < 4; ++i) {
    f.step({f.armor});
    require(
      f.tracker.state() == "detecting", "confirmation requires consecutive successful frames");
  }
  f.step({f.armor});
  const auto id = f.tracker.track_id();
  require(
    f.tracker.state() == "tracking" && id == first_id + 1,
    "five consecutive observations confirm a new track");
  f.warm();
  for (int i = 0; i < 70; ++i) {
    const auto targets = f.step({f.armor, f.unmatched()});
    require(!targets.empty(), "unmatched extra detection must not discard a valid track");
    const auto & r = f.tracker.frame().update;
    require(
      r.candidate_count[0] == 1 && r.observation_id[0] == 0 && r.accepted() > 0,
      "fixture contains a genuine partial association with an accepted update");
    require(
      f.tracker.state() == "tracking" && f.tracker.track_id() == id,
      "partial association must not demote or recreate the accepted target");
  }
  for (int cycle = 0; cycle < 2; ++cycle) {
    for (int i = 0; i < 15; ++i) require(!f.step({}).empty(), "short loss keeps the Target");
    f.step({f.armor});
    require(
      f.tracker.state() == "tracking" && f.tracker.track_id() == id,
      "accepted update resets missing count");
  }
}
void rejected_observations_and_timestamps(const std::string & config)
{
  TrackerCase f(config, 5, 3, true);
  f.warm();
  for (int i = 0; i < 3; ++i) {
    const auto targets = f.step({f.unmatched()});
    require(
      !targets.empty() && f.tracker.frame().status == auto_aim::FrameStatus::processed &&
        f.tracker.frame().update.accepted() == 0,
      "detected but unmatched is a failed update");
  }
  require(f.step({f.unmatched()}).empty(), "detections without accepted updates must expire too");
  f.warm();
  const auto id = f.tracker.track_id();
  f.step({f.armor});
  const auto before = f.tracker.model().updates();
  require(
    f.step({}, 0).empty() && f.tracker.model().updates() == before &&
      f.tracker.state() == "tracking",
    "duplicate timestamp must not consume a missing frame");
  require(
    f.step({}, -1).empty() && f.tracker.model().updates() == before &&
      f.tracker.state() == "tracking",
    "backwards timestamp must not consume a missing frame");
  require(
    f.step({}, 200).empty() && f.tracker.state() == "lost",
    "frame gap exits even without consuming the frame allowance");
  require(
    !f.step({f.armor}).empty() && f.tracker.track_id() == id + 1,
    "frame-gap reacquisition creates a fresh Target");
}
void nis_rejection_and_divergence(const std::string & config)
{
  TrackerCase partial(config, 5, 3, false, true);
  partial.warm();
  auto one_bad_edge = partial.armor;
  one_bad_edge.points[1].x += 20;
  one_bad_edge.points[2].x += 20;
  one_bad_edge.update_geometry();
  const auto rejected = partial.step({one_bad_edge});
  require(!rejected.empty(), "rejected observation preserves target tracking state");
  const auto & edge = partial.tracker.frame().update;
  require(
    edge.accepted() == 0 && edge.rejected() == 2 && partial.tracker.state() == "temp_lost",
    "a rejected edge must not leave a partial plate update");
  require(
    !partial.step({partial.armor}).empty() && partial.tracker.state() == "tracking",
    "one genuine full plate restores tracking");
  TrackerCase f(config, 5, 3, false, true);
  f.warm();
  // 上下端点反向偏移，整板拒绝。
  auto skewed = f.armor;
  for (int i = 0; i < 4; ++i) skewed.points[i].x += i < 2 ? 10 : -10;
  skewed.update_geometry();
  require(skewed.valid_corners(), "skewed plate must reach association");
  for (int i = 0; i < 4; ++i) {
    const auto targets = f.step({skewed});
    const auto & r = f.tracker.frame().update;
    require(
      r.nis_active && r.observation_id[0] == 0 && r.accepted() == 0 && r.rejected() == 2 &&
        r.bars[0].status == rmcs_ekf::LightbarStatus::nis &&
        r.bars[1].status == rmcs_ekf::LightbarStatus::nis,
      "both bars must report the same plate rejection");
    require(targets.empty() == (i == 3), "exactly three rejected frames retain the prediction");
  }
  TrackerCase d(config, 5, 1000);
  d.warm();
  auto targets = d.step({d.armor});
  const double limit = YAML::LoadFile(d.config)["ekf"]["diverge_cov"].as<double>();
  for (int i = 0; i < 1000; ++i) {
    targets = d.step({}, 33);
    const auto & p = d.tracker.model().covariance();
    if (targets.empty()) {
      require(
        p(0, 0) > limit || p(1, 1) > limit,
        "covariance divergence, not a hidden timeout, must cause this loss");
      require(d.tracker.state() == "lost", "divergence enters LOST before the frame allowance");
      return;
    }
  }
  require(false, "divergence fixture must reach its covariance limit");
}
void confirmation_boundaries_and_switching(const std::string & config)
{
  TrackerCase immediate(config, 1, 0);
  require(
    !immediate.step({immediate.armor}).empty() && immediate.tracker.state() == "tracking",
    "min_detect_count one confirms initialization immediately");
  require(immediate.step({}).empty(), "zero allowance loses on the first missing update");

  TrackerCase detecting(config, 5, 2);
  detecting.step({detecting.armor});
  require(
    detecting.step({}).empty() && detecting.tracker.state() == "lost",
    "a tentative track never consumes the confirmed track's loss allowance");

  TrackerCase main(config, 3, 4, true);
  main.armor.priority = auto_aim::ArmorPriority::third;
  main.warm();
  auto higher = main.armor;
  higher.name = auto_aim::ArmorName::one;
  higher.priority = auto_aim::ArmorPriority::first;
  const auto id = main.tracker.track_id();
  main.step({higher});
  require(
    main.tracker.track_id() == id + 1 && main.tracker.state() == "detecting",
    "main-camera priority switch starts confirmation for a new Target");
  main.step({higher});
  require(
    main.tracker.state() == "detecting", "second frame does not confirm a three-frame target");
  main.step({higher});
  require(main.tracker.state() == "tracking", "third frame confirms priority switch");

  // R = 1 px² 时，静止单板也能达到全向切换的收敛条件。
  TrackerCase omni(config, 3, 4, true, true);
  omni.armor.priority = auto_aim::ArmorPriority::third;
  omni.warm();
  omni.warm();
  omni.step({omni.armor});
  require(omni.tracker.model().converged(), "omni switching needs a converged track");
  higher = omni.armor;
  higher.name = auto_aim::ArmorName::one;
  higher.priority = auto_aim::ArmorPriority::first;
  const std::vector<omniperception::DetectionResult> queue{{{higher}, omni.time, 0., 0.}};
  omni.step({}, 10, queue);
  require(
    omni.tracker.state() == "switching", "higher-priority side camera detection enters switching");
  for (int i = 1; i < 200; ++i)
    require(
      !omni.step({}).empty() && omni.tracker.state() == "switching",
      "omni switching has a 200-frame allowance");
  require(omni.step({}).empty(), "omni turn timeout must still exit");
  omni.warm();
  omni.warm();
  const auto omni_id = omni.tracker.track_id();
  omni.step({}, 10, queue);
  auto neighbor = higher;
  neighbor.name = auto_aim::four;
  omni.step({neighbor});
  require(
    omni.tracker.state() == "switching" && omni.tracker.track_id() == omni_id,
    "equal priority alone cannot identify the camera handoff");
  const auto acquired = omni.step({neighbor, higher});
  require(
    !acquired.empty() && acquired.front().name == higher.name &&
      omni.tracker.frame().update.observation_id[0] == 1,
    "the handoff follows the selected name and size in the main image");
  require(
    omni.tracker.state() == "detecting" && omni.tracker.track_id() == omni_id + 1,
    "omni acquisition creates and confirms a new Target");
  omni.step({higher});
  require(omni.tracker.state() == "detecting", "omni acquisition needs consecutive confirmation");
  omni.step({higher});
  require(omni.tracker.state() == "tracking", "omni acquisition finishes confirmation");
}
}  // namespace
int main(int argc, char ** argv)
{
  int failures = 0;
  const auto run = [&](const char * name, auto fn) {
    try {
      fn();
      std::cout << "PASS " << name << '\n';
    } catch (const std::exception & e) {
      ++failures;
      std::cerr << "FAIL " << name << ": " << e.what() << '\n';
    }
  };
  const std::string config = argc > 1 ? argv[1] : "configs/daedalus.yaml";
  run("vertical motion", vertical_motion);
  run("isolated shift", isolated_shift);
  run("temporal support", temporal_support);
  run("initial information", initial_information);
  run("late geometry", late_geometry);
  run("lateral braking", lateral_stop);
  run("two observed plates", [&] { two_observed_plates(config); });
  run("aim switching", [&] { aim_switching(config); });
  run("observation geometry", observation_geometry);
  run("distorted projection derivatives", projection_jacobian);
  run("camera calibration", [&] { camera_calibration(config); });
  run("competing plates", competing_plates);
  run("observation indices", [&] { observation_indices(config); });
  run("shared plate", shared_plate);
  run("shared lightbar", shared_lightbar);
  run("visibility limit", visibility_limit);
  run("pixel-only tracking", [&] { tracking_pixels(config); });
  run("ignored frame", [&] { ignored_frame(config); });
  run("shooter yaw logic", [&] { shooter_yaw_logic(config); });
  run("standard shooting lifecycle", [&] { shooting_lifecycle(config, false); });
  run("omni shooting lifecycle", [&] { shooting_lifecycle(config, true); });
  run("frame allowance 2", [&] { target_lifecycle(config, 2, 10, false); });
  run("frame allowance 15", [&] { target_lifecycle(config, 15, 10, false); });
  run("frame allowance 15 at 50 FPS / omni", [&] { target_lifecycle(config, 15, 20, true); });
  run("consecutive confirmation and partial updates", [&] {
    confirmation_and_partial_updates(config);
  });
  run(
    "rejected observations and timestamps", [&] { rejected_observations_and_timestamps(config); });
  run("NIS rejection and covariance divergence", [&] { nis_rejection_and_divergence(config); });
  run("confirmation boundaries and priority switching", [&] {
    confirmation_boundaries_and_switching(config);
  });
  return failures ? 1 : 0;
}
