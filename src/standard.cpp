// #include <fmt/core.h>
// #include <chrono>
// #include <array>
// #include <memory>
// #include <opencv2/opencv.hpp>
// #include <thread>
// #include <yaml-cpp/yaml.h>

// #include "io/camera.hpp"
// #include "io/cboard.hpp"
// #include "io/Daedalus/daedalus_cboard.hpp"
// #include "tasks/auto_aim/aimer.hpp"
// #include "tasks/auto_aim/shooter.hpp"
// #include "tasks/auto_aim/solver.hpp"
// #include "tasks/auto_aim/tracker.hpp"
// #include "tasks/auto_aim/yolo.hpp"
// #include "tools/exiter.hpp"
// #include "tools/Foxglove/foxglove.hpp"
// #include "tools/logger.hpp"
// #include "tools/plotter.hpp"
// #include <nlohmann/json.hpp>
// #include "tools/math_tools.hpp"
// #include "tools/time_sync_config.hpp"

// using namespace std::chrono_literals;

// //ros2 run plotjuggler plotjuggler
// const std::string keys =
//   "{help h usage ? |      | 输出命令行参数说明}"
//   "{@config-path   | configs/standard3.yaml | 配置文件路径 }";

// int main(int argc, char * argv[])
// {
//   cv::CommandLineParser cli(argc, argv, keys);
//   auto config_path = cli.get<std::string>(0);
//   if (cli.has("help") || config_path.empty()) {
//     cli.printMessage();
//     return 0;
//   }

//   tools::Exiter exiter;
//   tools::Plotter plotter;
//   tools::FoxgloveServer foxglove(8765);
//   foxglove.configure_camera(config_path);
//   const auto time_sync = tools::time_sync::load_config(YAML::LoadFile(config_path));
//   tools::logger()->info(
//     "[time_sync] query=t_image-{}ms max_gap={}ms wait={}ms; EKF keeps original image time",
//     time_sync.imu_delay_ms, time_sync.max_gap_ms, time_sync.wait_ms);

//   // 仿真时在 yaml 里写 cboard_name: daedalus，真机不写或写 cboard
//   std::unique_ptr<io::CBoardBase> cboard_ptr;
//   {
//     auto yaml = YAML::LoadFile(config_path);
//     auto cboard_name =
//       yaml["cboard_name"] ? yaml["cboard_name"].as<std::string>() : "cboard";
//     if (cboard_name == "daedalus")
//       cboard_ptr = std::make_unique<io::DaedalusCBoard>(config_path);
//     else
//       cboard_ptr = std::make_unique<io::CBoard>(config_path);
//   }
//   auto & cboard = *cboard_ptr;
//   io::Camera camera(config_path);

//   auto_aim::YOLO detector(config_path, false);
//   auto_aim::Solver solver(config_path);
//   auto_aim::Tracker tracker(config_path, solver);
//   auto_aim::Aimer aimer(config_path);
//   auto_aim::Shooter shooter(config_path);

//   cv::Mat img;
//   std::chrono::steady_clock::time_point t;

//   //当前空闲
//   auto mode = io::Mode::idle;
//   auto last_mode = io::Mode::idle;

//   auto last_time = std::chrono::steady_clock::now();
//   double fps = 0.0;
//   std::array<std::size_t, 6> alignment_counts{};
//   auto last_alignment_log = std::chrono::steady_clock::now();
//   double max_alignment_wait_ms = 0;

//   while (!exiter.exit())
//   {
//     // 1. 读取图像
//     camera.read_for(img, t, 100ms);
//     if (img.empty()) {
//         cboard.send(io::Command{false, false, 0, 0});
//         std::this_thread::sleep_for(10ms);
//         continue;
//     }
//     cboard.mode = io::Mode::auto_aim;//强制自瞄
//     cboard.bullet_speed = 24.5; // 强制弹速

//     const auto aligned = cboard.imu_query(
//       tools::time_sync::query_time(t, time_sync.imu_delay_ms),
//       time_sync.max_gap_ms, time_sync.wait_ms);
//     ++alignment_counts[static_cast<std::size_t>(aligned.status)];
//     max_alignment_wait_ms = std::max(max_alignment_wait_ms, aligned.wait_ms);
//     const auto alignment_now = std::chrono::steady_clock::now();
//     if (alignment_now - last_alignment_log >= 1s) {
//       tools::logger()->info(
//         "[time_sync] ok={} empty={} before_buffer={} missing_right={} gap_too_large={} "
//         "invalid_sample={} wait_max_ms={:.3f}", alignment_counts[0], alignment_counts[1],
//         alignment_counts[2], alignment_counts[3], alignment_counts[4], alignment_counts[5],
//         max_alignment_wait_ms);
//       last_alignment_log = alignment_now;
//     }
//     if (!aligned.valid()) {
//       // Explicitly clear both enables so a previous firing command cannot persist.
//       cboard.send(io::Command{false, false, 0, 0});
//       tools::logger()->debug("[time_sync] skipped image_ns={} reason={} wait_ms={:.3f}",
//         std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(),
//         tools::time_sync::status_name(aligned.status), aligned.wait_ms);
//       if (cv::waitKey(1) == 'q') break;
//       continue;
//     }
//     const Eigen::Quaterniond q = aligned.q;

//     solver.set_R_gimbal2world(q);

//     // 3. 识别与解算
//     auto armors = detector.detect(img);
//     auto targets = tracker.track(armors, t);
//     auto command = aimer.aim(targets, t, cboard.bullet_speed);

//     // 射击逻辑
//     Eigen::Vector3d current_ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);
//     command.shoot = shooter.shoot(command, aimer, targets, current_ypr);

//     // 4. 发送数据
//     cboard.send(command);

//     //可视化
//     for(const auto& armor : armors) {
//         for(int i=0; i<4; i++)
//             cv::line(img, armor.points[i], armor.points[(i+1)%4], {0,255,0}, 2);
//     }

//     // Foxglove：推送（原始分辨率）图像 + 装甲板识别框 + TF + 3D 场景
//     foxglove.publish_image(img);
//     foxglove.publish_annotations(armors);
//     foxglove.publish_number_image(armors);
//     foxglove.publish_rmvision(armors, targets, aimer.debug_aim_point.xyza);
//     foxglove.publish_detector_markers(armors);
//     foxglove.publish_tracker_markers(targets);
//     foxglove.publish_tf(q);
//     foxglove.publish_scene(
//       armors, targets, aimer.debug_aim_point.valid, aimer.debug_aim_point.xyza, q);
//     foxglove.publish_prediction(targets);
//     const auto ground_truth = camera.ground_truth();
//     foxglove.publish_ground_truth(ground_truth);

//     // //红框
//     // if (!targets.empty() && aimer.debug_aim_point.valid) {
//     //     auto target = targets.front();
//     //     Eigen::Vector4d aim_xyza = aimer.debug_aim_point.xyza;

//     //     // 调用 solver 将世界坐标系下的 3D 预测点和 Yaw 角，重投影回 2D 像素坐标
//     //     auto image_points = solver.reproject_armor(
//     //         aim_xyza.head(3),
//     //         aim_xyza[3],
//     //         target.armor_type,
//     //         target.name
//     //     );

//     //     // 使用红色 (0, 0, 255) 连线绘制预测框
//     //     for(int i = 0; i < 4; i++) {
//     //         cv::line(img, image_points[i], image_points[(i+1)%4], {0, 0, 255}, 2);
//     //     }
//     // }

//     cv::resize(img, img, {}, 0.5, 0.5);
//     // --- 绘制文字 ---
//     int font = cv::FONT_HERSHEY_SIMPLEX;
//     double scale = 0.7; // 字体大小
//     int thickness = 1;  // 字体粗细

//     // 1. 第一行：FPS (青色)
//     auto current_time = std::chrono::steady_clock::now();
//     std::chrono::duration<double> diff = current_time - last_time;
//     fps = 1.0 / diff.count();
//     last_time = current_time;
//     std::string text_fps = fmt::format("FPS: {:.1f}", fps);
//     cv::putText(img, text_fps, cv::Point(10, 20), font, scale, cv::Scalar(255, 255, 255), thickness);
//     // 2. 第二行：Yaw 和 Pitch (绿色)
//     std::string text_angles = fmt::format("Yaw: {:.2f}  Pitch: {:.2f}", command.yaw, command.pitch);
//     cv::putText(img, text_angles, cv::Point(10, 40), font, scale, cv::Scalar(0, 255, 0), thickness);
//     // 3. 第三行：Shoot 0/1 (红色)
//     // Shoot 状态通过三目运算符转换为 1 或 0
//     std::string text_shoot = fmt::format("Shoot: {}", command.shoot ? 1 : 0);
//     cv::putText(img, text_shoot, cv::Point(10, 60), font, scale, cv::Scalar(0, 0, 255), thickness);

//     // Foxglove 调试曲线（Plot 面板可直接选字段）
//     foxglove.publish_debug(
//       fps, command, targets, armors, aimer.debug_aim_point.valid, aimer.debug_aim_point.xyza,
//       current_ypr, ground_truth);

//     cv::imshow("Standard Test", img);
//     if (cv::waitKey(1) == 'q') break;

//     // //曲线可视化
//     // nlohmann::json debug_data;
//     // // 1. 记录变量
//     // if (!targets.empty())
//     // {
//     //     auto target = targets.front();
//     //     debug_data["kf_y"] = target.ekf_x()[2]; // EKF预测的X
//     //     debug_data["kf_vy"] = target.ekf_x()[3]; // EKF预测的VX
//     // }
//     //   // 2. 记录控制指令
//     // debug_data["cmd_yaw"] = command.yaw;
//     // // debug_data["cmd_pitch"] = command.pitch;
//     //   // 3. 发送！
//     // plotter.plot(debug_data);
//   }

//   cboard.send(io::Command{false, false, 0, 0});
//   return 0;
// }
#include <fmt/core.h>

#include <chrono>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/cboard.hpp"
#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/Foxglove/foxglove.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

using namespace std::chrono_literals;

//ros2 run plotjuggler plotjuggler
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
  tools::Plotter plotter;

  io::CBoard cboard(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO detector(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);
  auto_aim::Shooter shooter(config_path);
  std::size_t fire_track_id = 0;

  tools::FoxgloveServer foxglove(8765);
  foxglove.configure_camera(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  //当前空闲
  auto mode = io::Mode::idle;
  auto last_mode = io::Mode::idle;

  auto last_time = std::chrono::steady_clock::now();
  double fps = 0.0;

  while (!exiter.exit()) {
    // 1. 读取图像
    camera.read(img, t);
    if (img.empty()) {
      std::this_thread::sleep_for(10ms);
      continue;
    }
    cboard.mode = io::Mode::auto_aim;  //强制自瞄
    cboard.bullet_speed = 24.5;        // 强制弹速

    Eigen::Quaterniond q = cboard.imu_at(t - 1ms);

    solver.set_R_gimbal2world(q);

    // 3. 识别与解算
    auto armors = detector.detect(img);
    auto targets = tracker.track(armors, t);
    const auto track_id = tracker.runtime_stats().track_id;
    if (track_id != fire_track_id) {
      aimer.reset();
      fire_track_id = track_id;
    }
    auto command = aimer.aim(targets, t, cboard.bullet_speed);

    // 射击逻辑
    // 视觉使用图像对应姿态，发弹检查使用最新真实 IMU 样本。
    command.shoot = shooter.shoot(command, aimer.fire_plan(), cboard.latest_imu(), solver);
    // 图像诊断曲线记录图像对应时刻的姿态。
    const Eigen::Vector3d current_ypr = tools::eulers(solver.R_gimbal2world(), 2, 1, 0);

    // 4. 发送数据
    cboard.send(command);

    const auto current_time = std::chrono::steady_clock::now();
    const std::chrono::duration<double> diff = current_time - last_time;
    fps = 1.0 / diff.count();
    last_time = current_time;

    const bool aim_valid = aimer.debug_aim_point.valid;
    const Eigen::Vector4d aim_xyza =
      aim_valid ? aimer.debug_aim_point.xyza : Eigen::Vector4d::Zero();
    foxglove.publish_annotations(armors);
    foxglove.publish_number_image(armors);
    foxglove.publish_rmvision(armors, targets, aim_xyza);
    foxglove.publish_detector_markers(armors);
    foxglove.publish_tracker_markers(targets);
    const Eigen::Quaterniond gimbal_world_q(solver.R_gimbal2world());
    foxglove.publish_tf(gimbal_world_q);
    foxglove.publish_scene(armors, targets, aim_valid, aim_xyza, gimbal_world_q);
    foxglove.publish_prediction(targets);
    foxglove.publish_debug(
      fps, command, targets, armors, aim_valid, aim_xyza, current_ypr, {}, &aimer.fire_plan(),
      &shooter.diagnostics());

    // 本地窗口与 Foxglove 使用同一份画面，原始图像供相机话题使用。
    if (!display && !foxglove.has_clients()) continue;
    cv::Mat window = img.clone();

    //可视化
    for (const auto & armor : armors) {
      for (int i = 0; i < 4; i++)
        cv::line(window, armor.points[i], armor.points[(i + 1) % 4], {0, 255, 0}, 2);
    }

    // //红框
    // if (!targets.empty() && aimer.debug_aim_point.valid) {
    //     auto target = targets.front();
    //     Eigen::Vector4d aim_xyza = aimer.debug_aim_point.xyza;

    //     // 调用 solver 将世界坐标系下的 3D 预测点和 Yaw 角，重投影回 2D 像素坐标
    //     auto image_points = solver.reproject_armor(
    //         aim_xyza.head(3),
    //         aim_xyza[3],
    //         target.armor_type,
    //         target.name
    //     );

    //     // 使用红色 (0, 0, 255) 连线绘制预测框
    //     for(int i = 0; i < 4; i++) {
    //         cv::line(img, image_points[i], image_points[(i+1)%4], {0, 0, 255}, 2);
    //     }
    // }

    cv::resize(window, window, {}, 0.5, 0.5);
    // --- 绘制文字 ---
    int font = cv::FONT_HERSHEY_SIMPLEX;
    double scale = 0.7;  // 字体大小
    int thickness = 1;   // 字体粗细

    // 1. 第一行：FPS (青色)
    std::string text_fps = fmt::format("FPS: {:.1f}", fps);
    cv::putText(
      window, text_fps, cv::Point(10, 20), font, scale, cv::Scalar(255, 255, 255), thickness);
    // 2. 第二行：Yaw 和 Pitch (绿色)
    std::string text_angles = fmt::format("Yaw: {:.2f}  Pitch: {:.2f}", command.yaw, command.pitch);
    cv::putText(
      window, text_angles, cv::Point(10, 40), font, scale, cv::Scalar(0, 255, 0), thickness);
    // 3. 第三行：Shoot 0/1 (红色)
    // Shoot 状态通过三目运算符转换为 1 或 0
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

    // //曲线可视化
    // nlohmann::json debug_data;
    // // 1. 记录变量
    // if (!targets.empty())
    // {
    //     auto target = targets.front();
    //     debug_data["kf_y"] = target.ekf_x()[2]; // EKF预测的X
    //     debug_data["kf_vy"] = target.ekf_x()[3]; // EKF预测的VX
    // }
    //   // 2. 记录控制指令
    // debug_data["cmd_yaw"] = command.yaw;
    // // debug_data["cmd_pitch"] = command.pitch;
    //   // 3. 发送！
    // plotter.plot(debug_data);
  }

  return 0;
}
