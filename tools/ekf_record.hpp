#ifndef TOOLS__EKF_RECORD_HPP
#define TOOLS__EKF_RECORD_HPP

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

#include "tasks/omniperception/detection.hpp"

namespace tools
{
inline constexpr char kEkfAlgorithm[] = "RobotModel4_v0.81";

// 在跟踪器筛选和排序前记录输入，数组下标就是本帧的原始观测编号。
class EkfRecorder
{
public:
  explicit EkfRecorder(const std::string & config_path)
  {
    const char * root = std::getenv("HHH_EKF_RECORD_DIR");
    if (!root || !*root) return;
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto dir = std::filesystem::path(root) / std::to_string(now.count());
    std::filesystem::create_directories(dir);
    std::filesystem::copy_file(config_path, dir / "config.yaml");
    output_.exceptions(std::ios::failbit | std::ios::badbit);
    output_.open(dir / "observations.jsonl");
  }

  void record(
    const std::list<auto_aim::Armor> & armors, std::chrono::steady_clock::time_point t,
    const Eigen::Quaterniond & q,
    const std::vector<omniperception::DetectionResult> * omni = nullptr)
  {
    if (!output_.is_open()) return;
    nlohmann::json frame = {
      {"algorithm", kEkfAlgorithm},
      {"timestamp_ns", ns(t)},
      {"imu_wxyz", {q.w(), q.x(), q.y(), q.z()}},
      {"armors", observations(armors)}};
    if (omni) {
      auto & queue = frame["omni"] = nlohmann::json::array();
      for (const auto & item : *omni)
        queue.push_back(
          {{"timestamp_ns", ns(item.timestamp)},
           {"delta_yaw", item.delta_yaw},
           {"delta_pitch", item.delta_pitch},
           {"armors", observations(item.armors)}});
    }
    output_ << frame.dump() << '\n';
  }

private:
  std::ofstream output_;

  static std::int64_t ns(std::chrono::steady_clock::time_point t)
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
  }

  static nlohmann::json observations(const std::list<auto_aim::Armor> & armors)
  {
    auto result = nlohmann::json::array();
    for (const auto & a : armors) {
      auto corners = nlohmann::json::array();
      for (const auto & p : a.points) corners.push_back({p.x, p.y});
      result.push_back(
        {{"color", a.color},
         {"name", a.name},
         {"type", a.type},
         {"priority", a.priority},
         {"center_norm", {a.center_norm.x, a.center_norm.y}},
         {"corners", std::move(corners)}});
    }
    return result;
  }
};
}  // namespace tools

#endif  // TOOLS__EKF_RECORD_HPP
