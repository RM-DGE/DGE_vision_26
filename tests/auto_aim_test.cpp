// 离线视频与同名 txt，每行依次为图像时间（秒）和四元数 w x y z。
// ./build/auto_aim_test <视频前缀> -c=configs/standard3.yaml -s=0 -e=500

#include <fmt/core.h>

#include <chrono>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/visualizer.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

const std::string keys =
  "{help h usage ? |                   | 输出命令行参数说明 }"
  "{config-path c  | configs/standard3.yaml | yaml配置文件的路径}"
  "{start-index s  | 0                 | 视频起始帧下标    }"
  "{end-index e    | 0                 | 视频结束帧下标    }"
  "{@input-path    | assets/demo/demo  | avi和txt文件的路径}";

int main(int argc, char * argv[])
{
  // 读取命令行参数
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto input_path = cli.get<std::string>(0);
  auto config_path = cli.get<std::string>("config-path");
  auto start_index = cli.get<int>("start-index");
  auto end_index = cli.get<int>("end-index");

  tools::Plotter plotter;
  tools::Exiter exiter;  // 监听 Ctrl+C，用于安全退出主循环

  // 视频与姿态数据同名，仅扩展名不同
  auto video_path = fmt::format("{}.avi", input_path);
  auto text_path = fmt::format("{}.txt", input_path);
  cv::VideoCapture video(video_path);
  std::ifstream text(text_path);

  // 依次构造自瞄各模块，均从同一份 yaml 配置读取参数
  auto_aim::YOLO yolo(config_path);                // 神经网络检测装甲板
  auto_aim::Solver solver(config_path);            // 世界系/相机系解算与重投影
  auto_aim::Tracker tracker(config_path, solver);  // 目标跟踪与 EKF 状态估计
  auto_aim::Aimer aimer(config_path);              // 弹道解算并生成云台指令

  cv::Mat img;
  auto t0 = std::chrono::steady_clock::now();

  // 视频和 txt 都跳到起始帧，保证图像与姿态数据对齐
  video.set(cv::CAP_PROP_POS_FRAMES, start_index);
  for (int i = 0; i < start_index; i++) {
    double t, w, x, y, z;
    text >> t >> w >> x >> y >> z;
  }

  for (int frame_count = start_index; !exiter.exit(); frame_count++) {
    if (end_index > 0 && frame_count > end_index) break;  // 到达结束帧则停止

    video.read(img);
    if (img.empty()) break;  // 视频读完

    double t, w, x, y, z;
    if (!(text >> t >> w >> x >> y >> z)) break;
    // txt 中是相对视频开头的秒数，这里换算成 steady_clock 时间点
    auto timestamp = t0 + std::chrono::microseconds(int(t * 1e6));

    /// 自瞄核心逻辑

    // 更新云台到世界系的旋转（四元数顺序 w,x,y,z）
    solver.set_R_gimbal2world({w, x, y, z});

    // 1) 检测装甲板；2) 跟踪并估计目标状态；3) 解算云台指令
    auto yolo_start = std::chrono::steady_clock::now();
    auto armors = yolo.detect(img, frame_count);

    auto tracker_start = std::chrono::steady_clock::now();
    auto targets = tracker.track(armors, timestamp);

    if (tracker.frame().status == auto_aim::FrameStatus::ignored) continue;
    auto aimer_start = std::chrono::steady_clock::now();
    auto command = aimer.aim(targets, timestamp, 27, false);  // 27 为弹速 m/s

    // 各阶段耗时（毫秒），用于评估整条链路的实时性
    auto finish = std::chrono::steady_clock::now();
    tools::logger()->info(
      "[{}] yolo: {:.1f}ms, tracker: {:.1f}ms, aimer: {:.1f}ms", frame_count,
      tools::delta_time(tracker_start, yolo_start) * 1e3,
      tools::delta_time(aimer_start, tracker_start) * 1e3,
      tools::delta_time(finish, aimer_start) * 1e3);

    auto_aim::draw_main_view(
      img, armors, targets, solver, aimer.debug_aim_point, tracker.state(), command, 0,
      &aimer.fire_plan());

    nlohmann::json data;
    data["armor_num"] = armors.size();
    data["gimbal_yaw"] = tools::eulers(solver.R_gimbal2world(), 2, 1, 0)[0] * 57.3;
    data["cmd_yaw"] = command.yaw * 57.3;
    data["cmd_pitch"] = command.pitch * 57.3;
    data["aim_valid"] = aimer.debug_aim_point.valid;
    if (!armors.empty()) {
      data["armor_center_x"] = armors.front().center_norm.x;
      data["armor_center_y"] = armors.front().center_norm.y;
    }
    const auto & report = tracker.frame().update;
    data["accepted"] = report.accepted();
    data["rejected"] = report.rejected();
    data["ambiguous"] = report.ambiguous;
    data["observation_id"] = report.observation_id;
    if (!targets.empty()) {
      const auto & target = targets.front();
      const auto state = target.state();
      data["x"] = state.x;
      data["y"] = state.y;
      data["z"] = state.z;
      data["vx"] = state.vx;
      data["vy"] = state.vy;
      data["vz"] = state.vz;
      data["a"] = state.rotation_angle * 57.3;
      data["w"] = state.rotation_speed;
      data["r"] = state.radius_forward;
      data["l"] = state.radius_lateral;
      data["h"] = state.height_lateral;
      data["last_id"] = target.last_id();
    }

    plotter.plot(data);

    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(30);  // 约 33 fps 的播放速度
    if (key == 'q') break;
  }

  return 0;
}
