// Live overlay diagnostic for the ballistic trajectory used by Aimer.
//
// This is a standalone test executable, not part of standard/sentry or the
// production Foxglove path. It runs the real camera -> YOLO -> EKF/Tracker ->
// Aimer pipeline and draws the current no-drag ballistic arc on the live image
// whenever Aimer has a valid aim point. It does not fire.
//
// Build (full build, not EKF_ONLY):
//   cmake --build build/v080-full --target ballistic_overlay_test
//
// Run read-only (does not drive the gimbal):
//   ./build/v080-full/ballistic_overlay_test configs/standard3.yaml
//
// Optional --control sends Aimer's yaw/pitch/velocity/acceleration command with
// shoot=false, so the gimbal follows the live aim while the arc is displayed:
//   ./build/v080-full/ballistic_overlay_test configs/standard3.yaml --control
//
// Press q or Ctrl-C to exit. The arc is the ideal no-drag model from the
// gimbal/world origin to the predicted aim point, not a measured projectile.

#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/visualizer.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/time_sync_config.hpp"
#include "tools/trajectory.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kGravity = 9.7833;
constexpr int kArcSamples = 48;
const cv::Scalar kArcColor{0, 165, 255};  // orange, same convention as test plot

double sample_arc(
  cv::Mat & canvas, const auto_aim::Solver & solver, const Eigen::Vector3d & target,
  double bullet_speed, double & fly_time)
{
  if (!target.allFinite() || !std::isfinite(bullet_speed) || bullet_speed < 14.0) return 0.0;
  const double distance = std::hypot(target.x(), target.y());
  if (distance < 0.01) return 0.0;

  const tools::Trajectory trajectory(bullet_speed, distance, target.z());
  if (trajectory.unsolvable || !std::isfinite(trajectory.fly_time) || trajectory.fly_time <= 0.0)
    return 0.0;

  const double bearing = std::atan2(target.y(), target.x());
  const double horizontal_speed = bullet_speed * std::cos(trajectory.pitch);
  const double vertical_speed = bullet_speed * std::sin(trajectory.pitch);
  bool has_previous = false;
  cv::Point previous;
  for (int i = 0; i <= kArcSamples; ++i) {
    const double t = trajectory.fly_time * static_cast<double>(i) / kArcSamples;
    const double horizontal = horizontal_speed * t;
    const Eigen::Vector3d point(
      std::cos(bearing) * horizontal, std::sin(bearing) * horizontal,
      vertical_speed * t - 0.5 * kGravity * t * t);
    const auto pixels = solver.world2pixel({cv::Point3f(
      static_cast<float>(point.x()), static_cast<float>(point.y()),
      static_cast<float>(point.z()))});
    if (pixels.size() != 1) {
      has_previous = false;
      continue;
    }
    if (has_previous) cv::line(canvas, previous, pixels.front(), kArcColor, 2, cv::LINE_AA);
    previous = pixels.front();
    has_previous = true;
  }
  fly_time = trajectory.fly_time;
  return distance;
}

void usage(const char * program)
{
  std::cerr << "Usage: " << program << " [config.yaml] [--control]\n"
            << "  default config: configs/standard3.yaml\n"
            << "  --control: send Aimer control with shoot=false (default: read-only)\n"
            << "  --help, -h: show this help\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path = "configs/standard3.yaml";
  bool send_control = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      return 0;
    }
    if (arg == "--control") {
      send_control = true;
      continue;
    }
    config_path = arg;
  }

  const std::string window_name = "ballistic overlay (model)";
  tools::Exiter exiter;

  const auto time_sync = tools::time_sync::load_config(YAML::LoadFile(config_path));
  auto cboard = io::make_cboard(config_path);
  io::Camera camera(config_path);
  auto_aim::YOLO detector(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);

  cv::namedWindow(window_name, cv::WINDOW_NORMAL);
  cv::resizeWindow(window_name, 1280, 960);

  const io::Command disabled{false, false, 0, 0};
  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;

  while (!exiter.exit()) {
    if (!camera.read_for(img, timestamp, 100ms) || img.empty()) {
      if (send_control) cboard->send(disabled);
      continue;
    }

    const auto aligned = cboard->image_imu(timestamp, time_sync);
    if (!aligned.valid()) {
      if (send_control) cboard->send(disabled);
      continue;
    }
    solver.set_R_gimbal2world(aligned.q);

    auto armors = detector.detect(img);
    auto targets = tracker.track(armors, timestamp);
    if (tracker.frame().status == auto_aim::FrameStatus::ignored) {
      if (send_control) cboard->send(disabled);
      continue;
    }

    const double bullet_speed = cboard->bullet_speed.load();
    auto command = aimer.aim(targets, timestamp, bullet_speed);
    command.shoot = false;  // live overlay is diagnostic only; never fire
    if (send_control) cboard->send(command);

    cv::Mat view = img.clone();
    auto_aim::draw_main_view(
      view, armors, targets, solver, aimer.debug_aim_point, tracker.state(), command, 0,
      &aimer.fire_plan());

    if (aimer.debug_aim_point.valid) {
      double fly_time = 0.0;
      const double distance =
        sample_arc(view, solver, aimer.debug_aim_point.xyza.head<3>(), bullet_speed, fly_time);
      if (distance > 0.0) {
        char text[160];
        std::snprintf(
          text, sizeof(text), "MODEL ARC  speed %.1f m/s  range %.2f m  fly %.3f s", bullet_speed,
          distance, fly_time);
        cv::putText(
          view, text, {12, view.rows - 16}, cv::FONT_HERSHEY_SIMPLEX, 0.65, kArcColor, 2,
          cv::LINE_AA);
      }
    }

    cv::imshow(window_name, view);
    if (cv::waitKey(1) == 'q') break;
  }

  if (send_control) cboard->send(disabled);
  cv::destroyWindow(window_name);
  return 0;
}
