// 主相机跟踪四板目标。左右 USB 负责搜索和目标切换，偏角阶段不发弹。

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <chrono>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#ifdef SENTRY_ROS2
#include "io/ros2/mcu_ros_bridge.hpp"
#endif
#include "io/usbcamera/usbcamera.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/visualizer.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/omniperception/decider.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tasks/omniperception/visualizer.hpp"
#include "tools/Foxglove/foxglove.hpp"
#include "tools/ekf_record.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/time_sync_config.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                     | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml | 位置参数，yaml配置文件路径 }"
  "{d display      |                     | 显示主相机和全向感知画面       }";

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  if (config_path.empty()) {
    cli.printMessage();
    return 0;
  }
  auto display = cli.has("display");

  tools::Exiter exiter;

  const auto yaml = YAML::LoadFile(config_path);
  const auto time_sync = tools::time_sync::load_config(yaml);
  tools::logger()->info(
    "[time_sync] query=t_image-{}ms max_gap={}ms wait={}ms", time_sync.imu_delay_ms,
    time_sync.max_gap_ms, time_sync.wait_ms);

  auto cboard = io::make_cboard(config_path);
#ifdef SENTRY_ROS2
  // 导航只订阅电控数据。控制指令仍由主循环直接发送。
  io::McuRosBridge bridge(*cboard, config_path);
#endif
  io::Camera camera(config_path);
  io::USBCamera usbcam1(yaml["usb_left_device"].as<std::string>(), config_path);
  io::USBCamera usbcam2(yaml["usb_right_device"].as<std::string>(), config_path);

  // 自瞄各模块
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);
  tools::EkfRecorder recorder(config_path);

  // 全向感知：两路 USB 各一个线程、各一个 YOLO 实例
  omniperception::Decider decider(config_path);
  omniperception::Perceptron perceptron(usbcam1, usbcam2, decider, config_path, display);

  // Foxglove：主相机图像、识别框、TF、3D 场景和调试曲线
  tools::FoxgloveServer foxglove(8765);
  foxglove.configure_camera(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;
  auto last_time = std::chrono::steady_clock::now();
  double fps = 0.0;
  std::array<std::size_t, 6> alignment_counts{};
  auto last_alignment_log = std::chrono::steady_clock::now();
  double max_alignment_wait_ms = 0;

  while (!exiter.exit()) {
    // 1. 工业相机取图
    camera.read_for(img, timestamp, 100ms);
    if (img.empty()) {
      shooter.reset();
      cboard->send(io::Command{false, false, 0, 0});
      std::this_thread::sleep_for(10ms);
      continue;
    }

    // 2. 取图像时刻的云台姿态
    const auto aligned = cboard->image_imu(timestamp, time_sync);
    ++alignment_counts[static_cast<std::size_t>(aligned.status)];
    max_alignment_wait_ms = std::max(max_alignment_wait_ms, aligned.wait_ms);
    const auto alignment_now = std::chrono::steady_clock::now();
    if (alignment_now - last_alignment_log >= 1s) {
      tools::logger()->info(
        "[time_sync] ok={} empty={} before_buffer={} missing_right={} gap_too_large={} "
        "invalid_sample={} wait_max_ms={:.3f}",
        alignment_counts[0], alignment_counts[1], alignment_counts[2], alignment_counts[3],
        alignment_counts[4], alignment_counts[5], max_alignment_wait_ms);
      last_alignment_log = alignment_now;
    }
    if (!aligned.valid()) {
      shooter.reset();
      cboard->send(io::Command{false, false, 0, 0});
      tools::logger()->debug(
        "[time_sync] skipped image_ns={} reason={} wait_ms={:.3f}",
        std::chrono::duration_cast<std::chrono::nanoseconds>(timestamp.time_since_epoch()).count(),
        tools::time_sync::status_name(aligned.status), aligned.wait_ms);
      if (display && cv::waitKey(1) == 'q') break;
      continue;
    }
    const Eigen::Quaterniond q = aligned.q;
    solver.set_R_gimbal2world(q);

    Eigen::Vector3d gimbal_pos = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    // 帧率统计，供 Foxglove 调试曲线使用
    auto now = std::chrono::steady_clock::now();
    auto dt = tools::delta_time(now, last_time);
    last_time = now;
    if (dt > 1e-6) fps = 1.0 / dt;

    /// 自瞄核心逻辑
    auto armors = yolo.detect(img);

    // 过滤非敌方、5 号、前哨站和无敌目标，并写入优先级
    decider.prepare(armors);

    // 两路 USB 的候选已按优先级排序
    auto detection_queue = perceptron.get_detection_queue();

    // 主相机跟踪与全向目标切换
    recorder.record(armors, timestamp, q, &detection_queue);
    auto [switch_target, targets] = tracker.track(detection_queue, armors, timestamp);
    if (tracker.frame().status == auto_aim::FrameStatus::ignored) {
      shooter.reset();
      cboard->send(io::Command{false, false, 0, 0});
      continue;
    }

    io::Command command{false, false, 0, 0};

    /// 全向感知逻辑
    if (tracker.state() == "switching") {
      aimer.reset();
      // 全向相机发现更高优先级目标：先把云台转过去，等主相机重新捕获
      command.control = !switch_target.armors.empty();
      command.shoot = false;
      command.pitch = tools::limit_rad(switch_target.delta_pitch);
      command.yaw = tools::limit_rad(switch_target.delta_yaw + gimbal_pos[0]);
    }

    else if (tracker.state() == "lost") {
      aimer.reset();
      // 主相机丢失目标：用两路 USB 的检测结果补盲
      command = decider.decide(detection_queue);
      command.yaw = tools::limit_rad(command.yaw + gimbal_pos[0]);
    }

    else {
      // 主相机正常跟踪：使用 Aimer 预测和弹道解算
      command = aimer.aim(targets, timestamp, cboard->bullet_speed.load());
    }

    /// 发射逻辑
    // switching/lost 阶段已清空瞄准点，补盲指令不能沿用上次发弹许可。
    command.shoot = shooter.shoot(command, aimer, targets, gimbal_pos);

    /// 下发云台/发射指令
    cboard->send(command);

    /// Foxglove：图像、识别框、TF、3D 场景和调试曲线
    const bool aim_valid = aimer.debug_aim_point.valid;
    const Eigen::Vector4d aim_xyza =
      aim_valid ? aimer.debug_aim_point.xyza : Eigen::Vector4d::Zero();

    if (foxglove.has_clients()) solver.prepare_display(armors);
    foxglove.publish_image(img);
    foxglove.publish_annotations(armors);
    foxglove.publish_number_image(armors);
    foxglove.publish_rmvision(armors, targets, aim_xyza, img.size());
    foxglove.publish_detector_markers(armors);
    foxglove.publish_tracker_markers(targets);
    const Eigen::Quaterniond gimbal_world_q(solver.R_gimbal2world());
    foxglove.publish_tf(gimbal_world_q);
    foxglove.publish_scene(tracker, armors, targets, aim_valid, aim_xyza, gimbal_world_q);
    foxglove.publish_prediction(targets);
    const auto truth = camera.ground_truth();
    foxglove.publish_ground_truth(truth);
    foxglove.publish_debug(
      tracker, fps, command, targets, armors, aim_valid, aim_xyza, gimbal_pos, truth,
      &aimer.fire_plan(), &shooter.diagnostics());

    /// 可视化
    if (display) {
      cv::Mat main_view = img.clone();
      auto_aim::draw_main_view(
        main_view, armors, targets, solver, aimer.debug_aim_point, tracker.state(), command,
        detection_queue.size(), &aimer.fire_plan());

      cv::Mat radar;
      omniperception::draw_omni_radar(
        radar, detection_queue, gimbal_pos[0], command, tracker.state());

      cv::resize(main_view, main_view, {}, 0.5, 0.5);
      cv::imshow("sentry_DGE", main_view);
      cv::imshow("omni", radar);

      // 两路 USB 原始画面
      auto usb_frames = perceptron.get_debug_frames();
      for (int i = 0; i < 2; ++i) {
        if (usb_frames[i].img.empty()) continue;
        cv::Mat usb_view;
        const auto title = (i == 0) ? "usb_left" : "usb_right";
        omniperception::draw_usb_view(usb_view, usb_frames[i], title);
        cv::imshow(title, usb_view);
      }

      if (cv::waitKey(1) == 'q') break;
    }
  }

  cboard->send(io::Command{false, false, 0, 0});
  if (display) cv::destroyAllWindows();

  return 0;
}
