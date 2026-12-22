#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/Foxglove/foxglove.hpp"
#include "tools/ekf_record.hpp"
#include "tools/exiter.hpp"
#include "tools/math_tools.hpp"
#include "tools/time_sync_config.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |      | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | 配置文件路径 }"
  "{d display      |      | 显示本地可视化窗口 }";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  const bool display = cli.has("display");
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;

  const auto time_sync = tools::time_sync::load_config(YAML::LoadFile(config_path));
  auto cboard = io::make_cboard(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO detector(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);
  tools::EkfRecorder recorder(config_path);

  tools::FoxgloveServer foxglove(8765);
  foxglove.configure_camera(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  auto last_time = std::chrono::steady_clock::now();
  double fps = 0.0;

  while (!exiter.exit()) {
    if (!camera.read_for(img, t, 100ms) || img.empty()) {
      cboard->send({false, false, 0, 0});
      continue;
    }
    const auto aligned = cboard->image_imu(t, time_sync);
    if (!aligned.valid()) {
      cboard->send({false, false, 0, 0});
      continue;
    }
    const auto & q = aligned.q;
    solver.set_R_gimbal2world(q);

    auto armors = detector.detect(img);
    recorder.record(armors, t, q);
    auto targets = tracker.track(armors, t);
    if (tracker.frame().status == auto_aim::FrameStatus::ignored) {
      cboard->send(io::Command{false, false, 0, 0});
      continue;
    }
    auto command = aimer.aim(targets, t, cboard->bullet_speed.load());

    // 视觉使用图像对应姿态，发弹检查使用最新真实 IMU 样本。
    command.shoot = shooter.shoot(command, aimer.fire_plan(), cboard->latest_imu(), solver);
    cboard->send(command);

    const auto current_time = std::chrono::steady_clock::now();
    const std::chrono::duration<double> diff = current_time - last_time;
    fps = 1.0 / diff.count();
    last_time = current_time;

    const bool connected = foxglove.has_clients();
    if (!display && !connected) continue;
    if (connected) solver.prepare_display(armors);
    const bool aim_valid = aimer.debug_aim_point.valid;
    const Eigen::Vector4d aim_xyza =
      aim_valid ? aimer.debug_aim_point.xyza : Eigen::Vector4d::Zero();
    foxglove.publish_annotations(armors);
    foxglove.publish_number_image(armors);
    foxglove.publish_rmvision(armors, targets, aim_xyza, img.size());
    foxglove.publish_detector_markers(armors);
    foxglove.publish_tracker_markers(targets);
    const Eigen::Vector3d current_ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
    const Eigen::Quaterniond gimbal_world_q(solver.R_gimbal2world());
    foxglove.publish_tf(gimbal_world_q);
    foxglove.publish_scene(tracker, armors, targets, aim_valid, aim_xyza, gimbal_world_q);
    foxglove.publish_prediction(targets);
    const auto truth = camera.ground_truth();
    foxglove.publish_ground_truth(truth);
    foxglove.publish_debug(
      tracker, fps, command, targets, armors, aim_valid, aim_xyza, current_ypr, truth,
      &aimer.fire_plan(), &shooter.diagnostics());

    // 本地窗口与 Foxglove 使用同一份画面，原始图像供相机话题使用。
    cv::Mat window = img.clone();

    for (const auto & armor : armors) {
      for (int i = 0; i < 4; i++)
        cv::line(window, armor.points[i], armor.points[(i + 1) % 4], {0, 255, 0}, 2);
    }

    cv::resize(window, window, {}, 0.5, 0.5);
    int font = cv::FONT_HERSHEY_SIMPLEX;
    double scale = 0.7;  // 字体大小
    int thickness = 1;   // 字体粗细

    std::string text_fps = fmt::format("FPS: {:.1f}", fps);
    cv::putText(
      window, text_fps, cv::Point(10, 20), font, scale, cv::Scalar(255, 255, 255), thickness);
    std::string text_angles = fmt::format("Yaw: {:.2f}  Pitch: {:.2f}", command.yaw, command.pitch);
    cv::putText(
      window, text_angles, cv::Point(10, 40), font, scale, cv::Scalar(0, 255, 0), thickness);
    std::string text_shoot = fmt::format(
      "Shoot: {}  {}  plate {}", command.shoot ? 1 : 0,
      auto_aim::fire_mode_name(aimer.fire_plan().mode), aimer.fire_plan().locked_plate);
    cv::putText(
      window, text_shoot, cv::Point(10, 60), font, scale, cv::Scalar(0, 0, 255), thickness);

    foxglove.publish_image(img, 70, window);
    if (display) {
      cv::imshow("Standard Test", window);
      if (cv::waitKey(1) == 'q') break;
    }
  }

  cboard->send(io::Command{false, false, 0, 0});
  return 0;
}
