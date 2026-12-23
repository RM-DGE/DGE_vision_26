#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "tasks/auto_aim/tracker.hpp"
#include "tools/ekf_record.hpp"

namespace
{
using Json = nlohmann::json;

std::chrono::steady_clock::time_point timestamp(const Json & frame)
{
  return std::chrono::steady_clock::time_point(
    std::chrono::nanoseconds(frame.at("timestamp_ns").get<std::int64_t>()));
}

// 非有限像素写入 JSON 后为 null，回放时仍由 Tracker 按原观测编号筛选。
float pixel(const Json & value)
{
  return value.is_null() ? std::numeric_limits<float>::quiet_NaN() : value.get<float>();
}

std::list<auto_aim::Armor> read_armors(const Json & array)
{
  std::list<auto_aim::Armor> armors;
  for (const auto & a : array) {
    std::vector<cv::Point2f> points;
    for (const auto & p : a.at("corners")) {
      points.emplace_back(pixel(p.at(0)), pixel(p.at(1)));
    }
    auto & armor = armors.emplace_back(-1, 1.f, cv::Rect{}, std::move(points));
    armor.color = a.at("color").get<auto_aim::Color>();
    armor.name = a.at("name").get<auto_aim::ArmorName>();
    armor.type = a.at("type").get<auto_aim::ArmorType>();
    armor.priority = a.at("priority").get<auto_aim::ArmorPriority>();
    const auto & center = a.at("center_norm");
    armor.center_norm = cv::Point2f(pixel(center.at(0)), pixel(center.at(1)));
  }
  return armors;
}

Json trace(const auto_aim::Tracker & tracker, bool has_target)
{
  const auto & frame = tracker.frame();
  const auto & update = frame.update;
  Json result = {
    {"track_id", tracker.track_id()},          {"state", tracker.state()},
    {"frame_status", to_string(frame.status)}, {"dt", frame.dt},
    {"observation_id", update.observation_id}, {"candidate_count", update.candidate_count},
    {"ambiguous", update.ambiguous},           {"nis_active", update.nis_active},
    {"accepted", update.accepted()},           {"rejected", update.rejected()}};
  result["held_slot"] = update.held_slot;
  result["applied_slot"] = update.applied_slot;
  for (const auto & bar : update.bars) {
    Json entry = {{"status", to_string(bar.status)}};
    if (std::isfinite(bar.nis)) {
      entry["nis"] = bar.nis;
      entry["residual"] = {bar.residual[0], bar.residual[1], bar.residual[2], bar.residual[3]};
    }
    result["bars"].push_back(std::move(entry));
  }
  if (has_target) {
    const auto & model = tracker.model();
    const auto & x = model.state();
    result["x"] = std::vector<double>(x.data(), x.data() + x.size());
    result["geometry_ready"] = model.geometry_ready();
    for (int i = 0; i < x.size(); ++i) result["variance"].push_back(model.covariance()(i, i));
  }
  return result;
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 3) {
    std::cout << "Usage: ekf_replay RUN_DIRECTORY OUTPUT.jsonl\n";
    return 2;
  }
  try {
    const std::filesystem::path run(argv[1]), output(argv[2]);
    if (std::filesystem::exists(output)) throw std::runtime_error("Output already exists");
    const auto config = (run / "config.yaml").string();
    auto_aim::Solver solver(config);
    auto_aim::Tracker tracker(config, solver);
    std::ifstream input(run / "observations.jsonl");
    if (!input) throw std::runtime_error("Cannot open observations.jsonl");
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    std::string line;
    std::size_t frames = 0;
    while (std::getline(input, line)) {
      const auto j = Json::parse(line);
      if (j.at("algorithm") != tools::kEkfAlgorithm)
        throw std::runtime_error("Expected v0.81 observations");
      const auto q = j.at("imu_wxyz").get<std::array<double, 4>>();
      solver.set_R_gimbal2world(Eigen::Quaterniond(q[0], q[1], q[2], q[3]));
      auto armors = read_armors(j.at("armors"));
      const auto t = timestamp(j);
      std::list<auto_aim::Target> targets;
      if (j.contains("omni")) {
        std::vector<omniperception::DetectionResult> queue;
        for (const auto & item : j.at("omni")) {
          queue.push_back(
            {read_armors(item.at("armors")), timestamp(item), item.at("delta_yaw"),
             item.at("delta_pitch")});
        }
        targets = std::get<1>(tracker.track(queue, armors, t));
      } else {
        targets = tracker.track(armors, t);
      }
      auto result = trace(tracker, !targets.empty());
      result["frame_id"] = frames++;
      result["timestamp_ns"] = j.at("timestamp_ns");
      if (!out.is_open()) out.open(output);
      out << result.dump() << '\n';
    }
    std::cout << "RobotModel4_v0.82 input=" << tools::kEkfAlgorithm << " frames=" << frames
              << " trace=" << output << '\n';
    return frames ? 0 : 2;
  } catch (const std::exception & e) {
    std::cerr << "ekf_replay: " << e.what() << '\n';
    return 1;
  }
}
