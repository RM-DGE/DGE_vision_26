/**
 * @file gimbal_velocity_test.cpp
 * @brief 云台角速度 / 角加速度读取与锯齿波能力参数标定测试
 *
 * 原理：
 *   当前 CBoard 串口 IMU 帧（0xAA）只上传姿态四元数，不直接上传角速度。
 *   本程序通过 CBoard::set_imu_observer 捕获每一帧原始 IMU 四元数，
 *   计算 ZYX 欧拉角（yaw/pitch），处理 yaw ±pi 过零后差分并低通滤波，
 *   得到实时角速度（rad/s）和角加速度（rad/s^2），用于标定火控锯齿波参数：
 *     - fire_control.max_yaw_speed
 *     - fire_control.max_yaw_acc
 *
 * 运行模式（--mode）：
 *   monitor  只读监视（默认，最安全）：不发控制帧，可配合遥控器手推/打满摇杆测极速与加速度
 *   step     往复阶跃激励：以当前云台角为基准，在 ±amp 间往复跳变（需 --drive=1 --yes=1）
 *   sine     正弦摆动激励：以当前云台角为基准，按幅度 amp、周期 period 正弦摆动（需 --drive=1 --yes=1）
 *
 * 用法：
 *   cmake --build build --target gimbal_velocity_test -j
 *   ./build/gimbal_velocity_test configs/standard3.yaml
 *   ./build/gimbal_velocity_test configs/standard3.yaml --duration=15 --csv=logs/gimbal_vel.csv
 *   ./build/gimbal_velocity_test configs/standard3.yaml --mode=step --axis=yaw --amp=30 --period=1.0 --drive=1 --yes=1 // 推荐
 *   ./build/gimbal_velocity_test configs/standard3.yaml --mode=sine --axis=yaw --amp=25 --period=1.2 --drive=1 --yes=1
 *
 * 退出码：
 *   0  正常完成并采集到有效速度样本
 *   1  参数或配置错误
 *   2  CBoard 初始化失败
 *   3  未收到足够 IMU 样本（检查串口、波特率、下位机供电）
 */

#include <fmt/format.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <string>
#include <thread>
#include <vector>

#include "io/cboard.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

using namespace std::chrono_literals;

namespace
{

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | yaml 配置文件路径 }"
  "{mode m         | monitor                | 模式: monitor(只读) / step(阶跃) / sine(正弦) }"
  "{axis x         | yaw                    | 激励轴: yaw / pitch (仅 step/sine 有效) }"
  "{duration d     | 20                     | 测试时长(秒)，0 表示直到 Ctrl+C }"
  "{amp a          | 25.0                   | 激励半幅(度)，围绕启动时当前角 ±amp 运动 }"
  "{period p       | 1.2                    | 激励周期(秒) }"
  "{vel_alpha      | 0.30                   | 角速度一阶低通系数 (0, 1]，越小越平滑 }"
  "{acc_alpha      | 0.20                   | 角加速度一阶低通系数 (0, 1]，越小越平滑 }"
  "{min_dt_ms      | 0.5                    | 丢弃小于该间隔的异常帧(ms) }"
  "{max_dt_ms      | 100.0                  | 超过该间隔视为断帧，重置差分状态(ms) }"
  "{plot           | 1                      | 1 = 通过 Plotter(UDP 9870) 输出实时曲线 }"
  "{csv            |                        | 可选：将逐帧速度/加速度保存为 CSV 文件 }"
  "{drive          | 0                      | 1 = 允许在 step/sine 下发送 control=1 控制帧 }"
  "{yes            | 0                      | drive=1 时的安全确认（云台会动，注意安全） }";

struct AxisKinematics
{
  double pos = 0.0;      // rad
  double raw_vel = 0.0;  // rad/s
  double vel = 0.0;      // filtered rad/s
  double raw_acc = 0.0;  // rad/s^2
  double acc = 0.0;      // filtered rad/s^2
};

double percentile(std::vector<double> values, double ratio)
{
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const double clamped = std::clamp(ratio, 0.0, 1.0);
  const auto idx = static_cast<std::size_t>(clamped * static_cast<double>(values.size() - 1));
  return values[idx];
}

}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("@config-path");
  const auto mode = cli.get<std::string>("mode");
  const auto axis = cli.get<std::string>("axis");
  const double duration_s = cli.get<double>("duration");
  const double amp_deg = cli.get<double>("amp");
  const double period_s = cli.get<double>("period");
  const double vel_alpha = cli.get<double>("vel_alpha");
  const double acc_alpha = cli.get<double>("acc_alpha");
  const double min_dt_s = cli.get<double>("min_dt_ms") * 1e-3;
  const double max_dt_s = cli.get<double>("max_dt_ms") * 1e-3;
  const bool enable_plot = cli.get<int>("plot") != 0;
  const auto csv_path = cli.get<std::string>("csv");
  const bool drive = cli.get<int>("drive") != 0;
  const bool confirmed = cli.get<int>("yes") != 0;

  if (config_path.empty() || !std::filesystem::exists(config_path)) {
    tools::logger()->error("配置文件不存在: {}", config_path);
    return 1;
  }
  if (mode != "monitor" && mode != "step" && mode != "sine") {
    tools::logger()->error("无效 --mode={}，可选: monitor / step / sine", mode);
    return 1;
  }
  if (axis != "yaw" && axis != "pitch") {
    tools::logger()->error("无效 --axis={}，可选: yaw / pitch", axis);
    return 1;
  }
  if (!(vel_alpha > 0.0 && vel_alpha <= 1.0) || !(acc_alpha > 0.0 && acc_alpha <= 1.0)) {
    tools::logger()->error("vel_alpha / acc_alpha 必须在 (0, 1] 范围内");
    return 1;
  }
  if (mode != "monitor" && (!drive || !confirmed)) {
    tools::logger()->error(
      "mode={} 会驱动云台运动，必须同时显式指定 --drive=1 --yes=1；仅读速度请使用 --mode=monitor",
      mode);
    return 1;
  }
  if (mode != "monitor" && (amp_deg <= 0.0 || amp_deg > 90.0 || period_s <= 0.1)) {
    tools::logger()->error(
      "激励参数不合理: amp={} deg (0,90], period={} s (>0.1)", amp_deg, period_s);
    return 1;
  }

  std::unique_ptr<io::CBoard> cboard;
  try {
    cboard = std::make_unique<io::CBoard>(config_path);
  } catch (const std::exception & e) {
    tools::logger()->error("CBoard 初始化失败: {}", e.what());
    return 2;
  }

  std::ofstream csv;
  if (!csv_path.empty()) {
    const auto parent = std::filesystem::path(csv_path).parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
    csv.open(csv_path);
    if (!csv.is_open()) {
      tools::logger()->error("无法打开 CSV 输出文件: {}", csv_path);
      return 1;
    }
    csv << "t_s,dt_ms,yaw_rad,yaw_vel_raw,yaw_vel,yaw_acc_raw,yaw_acc,"
           "pitch_rad,pitch_vel_raw,pitch_vel,pitch_acc_raw,pitch_acc,"
           "cmd_control,cmd_yaw_rad,cmd_pitch_rad\n";
  }

  // 在串口读线程回调里只做轻量拷贝入队，不阻塞串口接收。
  std::mutex queue_mutex;
  std::vector<io::ImuSample> pending_samples;
  pending_samples.reserve(256);
  cboard->set_imu_observer([&](const io::ImuSample & sample) {
    std::lock_guard<std::mutex> lock(queue_mutex);
    pending_samples.push_back(sample);
  });

  tools::Exiter exiter;
  std::unique_ptr<tools::Plotter> plotter;
  if (enable_plot) plotter = std::make_unique<tools::Plotter>();

  tools::logger()->info(
    "gimbal_velocity_test 启动: config={} mode={} axis={} duration={}s vel_alpha={:.2f} "
    "acc_alpha={:.2f}",
    config_path, mode, axis, duration_s, vel_alpha, acc_alpha);
  if (mode == "monitor") {
    tools::logger()->info(
      "当前为只读监视模式：请用遥控器左右/上下快速摆动云台以采集有效极速与加速度。");
  } else {
    tools::logger()->warn(
      "即将驱动云台运动 (mode={} axis={} amp=±{:.1f}deg period={:.2f}s)，请确保周围安全！", mode,
      axis, amp_deg, period_s);
  }

  const auto start_tp = std::chrono::steady_clock::now();
  auto last_log_tp = start_tp;
  std::uint64_t imu_frames_total = 0;
  std::uint64_t imu_frames_window = 0;

  bool has_prev_pos = false;
  bool has_prev_vel = false;
  std::chrono::steady_clock::time_point prev_tp{};
  double prev_yaw = 0.0;
  double prev_pitch = 0.0;

  AxisKinematics yaw_k{};
  AxisKinematics pitch_k{};

  bool base_angle_ready = false;
  double base_yaw = 0.0;
  double base_pitch = 0.0;
  std::chrono::steady_clock::time_point drive_start_tp{};
  io::Command last_cmd{false, false, 0.0, 0.0};

  std::vector<double> abs_yaw_vels;
  std::vector<double> abs_yaw_accs;
  std::vector<double> abs_pitch_vels;
  std::vector<double> abs_pitch_accs;
  abs_yaw_vels.reserve(4096);
  abs_yaw_accs.reserve(4096);
  abs_pitch_vels.reserve(4096);
  abs_pitch_accs.reserve(4096);

  double max_abs_yaw_vel = 0.0;
  double max_abs_yaw_acc = 0.0;
  double max_abs_pitch_vel = 0.0;
  double max_abs_pitch_acc = 0.0;

  std::vector<io::ImuSample> batch;
  batch.reserve(256);

  while (!exiter.exit()) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed_s = tools::delta_time(now, start_tp);
    if (duration_s > 0.0 && elapsed_s >= duration_s) break;

    batch.clear();
    {
      std::lock_guard<std::mutex> lock(queue_mutex);
      batch.swap(pending_samples);
    }

    for (const auto & sample : batch) {
      ++imu_frames_total;
      ++imu_frames_window;

      const Eigen::Vector3d ypr = tools::eulers(sample.q, 2, 1, 0);
      const double yaw = ypr[0];
      const double pitch = ypr[1];

      if (!base_angle_ready) {
        base_yaw = yaw;
        base_pitch = pitch;
        base_angle_ready = true;
        drive_start_tp = sample.timestamp;
      }

      if (!has_prev_pos) {
        prev_tp = sample.timestamp;
        prev_yaw = yaw;
        prev_pitch = pitch;
        yaw_k.pos = yaw;
        pitch_k.pos = pitch;
        has_prev_pos = true;
        continue;
      }

      const double dt = tools::delta_time(sample.timestamp, prev_tp);
      if (dt < min_dt_s) continue;
      if (dt > max_dt_s) {
        // 断帧后重置微分状态，避免产生虚假尖峰
        prev_tp = sample.timestamp;
        prev_yaw = yaw;
        prev_pitch = pitch;
        has_prev_vel = false;
        continue;
      }

      const double dyaw = tools::limit_rad(yaw - prev_yaw);
      const double dpitch = pitch - prev_pitch;
      const double raw_yaw_vel = dyaw / dt;
      const double raw_pitch_vel = dpitch / dt;

      const double prev_yaw_vel = yaw_k.vel;
      const double prev_pitch_vel = pitch_k.vel;

      yaw_k.pos = yaw;
      pitch_k.pos = pitch;
      yaw_k.raw_vel = raw_yaw_vel;
      pitch_k.raw_vel = raw_pitch_vel;

      if (!has_prev_vel) {
        yaw_k.vel = raw_yaw_vel;
        pitch_k.vel = raw_pitch_vel;
        yaw_k.raw_acc = 0.0;
        pitch_k.raw_acc = 0.0;
        yaw_k.acc = 0.0;
        pitch_k.acc = 0.0;
        has_prev_vel = true;
      } else {
        yaw_k.vel = vel_alpha * raw_yaw_vel + (1.0 - vel_alpha) * prev_yaw_vel;
        pitch_k.vel = vel_alpha * raw_pitch_vel + (1.0 - vel_alpha) * prev_pitch_vel;

        yaw_k.raw_acc = (yaw_k.vel - prev_yaw_vel) / dt;
        pitch_k.raw_acc = (pitch_k.vel - prev_pitch_vel) / dt;

        yaw_k.acc = acc_alpha * yaw_k.raw_acc + (1.0 - acc_alpha) * yaw_k.acc;
        pitch_k.acc = acc_alpha * pitch_k.raw_acc + (1.0 - acc_alpha) * pitch_k.acc;

        const double ayv = std::abs(yaw_k.vel);
        const double aya = std::abs(yaw_k.acc);
        const double apv = std::abs(pitch_k.vel);
        const double apa = std::abs(pitch_k.acc);

        abs_yaw_vels.push_back(ayv);
        abs_yaw_accs.push_back(aya);
        abs_pitch_vels.push_back(apv);
        abs_pitch_accs.push_back(apa);

        max_abs_yaw_vel = std::max(max_abs_yaw_vel, ayv);
        max_abs_yaw_acc = std::max(max_abs_yaw_acc, aya);
        max_abs_pitch_vel = std::max(max_abs_pitch_vel, apv);
        max_abs_pitch_acc = std::max(max_abs_pitch_acc, apa);
      }

      prev_tp = sample.timestamp;
      prev_yaw = yaw;
      prev_pitch = pitch;

      const double t_rel = tools::delta_time(sample.timestamp, start_tp);
      if (csv.is_open()) {
        csv << std::fixed << std::setprecision(6) << t_rel << ',' << (dt * 1e3) << ',' << yaw_k.pos
            << ',' << yaw_k.raw_vel << ',' << yaw_k.vel << ',' << yaw_k.raw_acc << ',' << yaw_k.acc
            << ',' << pitch_k.pos << ',' << pitch_k.raw_vel << ',' << pitch_k.vel << ','
            << pitch_k.raw_acc << ',' << pitch_k.acc << ',' << (last_cmd.control ? 1 : 0) << ','
            << last_cmd.yaw << ',' << last_cmd.pitch << '\n';
      }
    }

    // 激励模式下按主循环节奏发送目标角度（绝不发 shoot）
    if (mode != "monitor" && base_angle_ready) {
      const double t_drive = tools::delta_time(now, drive_start_tp);
      const double amp_rad = amp_deg * kDegToRad;
      double offset_rad = 0.0;
      if (mode == "step") {
        const double phase = std::fmod(t_drive, period_s);
        offset_rad = (phase < 0.5 * period_s) ? amp_rad : -amp_rad;
      } else if (mode == "sine") {
        offset_rad = amp_rad * std::sin(2.0 * M_PI * t_drive / period_s);
      }

      io::Command cmd{};
      cmd.control = true;
      cmd.shoot = false;
      cmd.yaw = (axis == "yaw") ? tools::limit_rad(base_yaw + offset_rad) : base_yaw;
      cmd.pitch = (axis == "pitch") ? (base_pitch + offset_rad) : base_pitch;
      cboard->send(cmd);
      last_cmd = cmd;
    }

    if (plotter && has_prev_vel) {
      nlohmann::json data;
      data["t"] = elapsed_s;
      data["yaw_deg"] = yaw_k.pos * kRadToDeg;
      data["yaw_vel"] = yaw_k.vel;
      data["yaw_acc"] = yaw_k.acc;
      data["pitch_deg"] = pitch_k.pos * kRadToDeg;
      data["pitch_vel"] = pitch_k.vel;
      data["pitch_acc"] = pitch_k.acc;
      if (last_cmd.control) {
        data["cmd_yaw_deg"] = last_cmd.yaw * kRadToDeg;
        data["cmd_pitch_deg"] = last_cmd.pitch * kRadToDeg;
      }
      plotter->plot(data);
    }

    const double log_dt = tools::delta_time(now, last_log_tp);
    if (log_dt >= 1.0) {
      const double hz = static_cast<double>(imu_frames_window) / log_dt;
      tools::logger()->info(
        "[t={:5.1f}s | IMU={:5.1f}Hz] "
        "yaw={:+6.1f}deg vel={:+5.2f}rad/s(max {:5.2f}) acc={:+6.1f}rad/s^2(max {:6.1f}) | "
        "pitch={:+5.1f}deg vel={:+5.2f} acc={:+6.1f}",
        elapsed_s, hz, yaw_k.pos * kRadToDeg, yaw_k.vel, max_abs_yaw_vel, yaw_k.acc,
        max_abs_yaw_acc, pitch_k.pos * kRadToDeg, pitch_k.vel, pitch_k.acc);
      imu_frames_window = 0;
      last_log_tp = now;
    }

    std::this_thread::sleep_for(5ms);
  }

  // 安全收尾：先释放云台控制，再注销回调
  if (mode != "monitor") {
    cboard->send(io::Command{false, false, 0.0, 0.0});
  }
  cboard->set_imu_observer({});
  if (csv.is_open()) csv.close();

  if (abs_yaw_vels.empty()) {
    tools::logger()->error(
      "未采集到有效 IMU 速度样本（收到总帧数={}），请检查串口连接。", imu_frames_total);
    return 3;
  }

  const double yaw_vel_p95 = percentile(abs_yaw_vels, 0.95);
  const double yaw_vel_p99 = percentile(abs_yaw_vels, 0.99);
  const double yaw_acc_p95 = percentile(abs_yaw_accs, 0.95);
  const double yaw_acc_p99 = percentile(abs_yaw_accs, 0.99);

  const double pitch_vel_p95 = percentile(abs_pitch_vels, 0.95);
  const double pitch_vel_p99 = percentile(abs_pitch_vels, 0.99);
  const double pitch_acc_p95 = percentile(abs_pitch_accs, 0.95);
  const double pitch_acc_p99 = percentile(abs_pitch_accs, 0.99);

  tools::logger()->info("================ 云台速度/加速度实测汇总 ================");
  tools::logger()->info("有效样本数: {} (总 IMU 帧: {})", abs_yaw_vels.size(), imu_frames_total);
  tools::logger()->info(
    "Yaw   | |vel| P95={:.2f}  P99={:.2f}  Max={:.2f} rad/s | |acc| P95={:.1f}  P99={:.1f}  "
    "Max={:.1f} rad/s^2",
    yaw_vel_p95, yaw_vel_p99, max_abs_yaw_vel, yaw_acc_p95, yaw_acc_p99, max_abs_yaw_acc);
  tools::logger()->info(
    "Pitch | |vel| P95={:.2f}  P99={:.2f}  Max={:.2f} rad/s | |acc| P95={:.1f}  P99={:.1f}  "
    "Max={:.1f} rad/s^2",
    pitch_vel_p95, pitch_vel_p99, max_abs_pitch_vel, pitch_acc_p95, pitch_acc_p99,
    max_abs_pitch_acc);
  tools::logger()->info(
    "锯齿波火控参考值（建议以 P95~P99 作为有效上限，留 capability_ratio=0.8 余量）:\n"
    "  fire_control:\n"
    "    max_yaw_speed: {:.2f}\n"
    "    max_yaw_acc: {:.1f}",
    yaw_vel_p99, yaw_acc_p99);
  if (!csv_path.empty()) {
    tools::logger()->info("详细数据已保存至: {}", csv_path);
  }
  return 0;
}
