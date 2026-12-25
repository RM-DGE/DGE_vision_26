#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <stdexcept>

#include "tools/math_tools.hpp"

namespace auto_aim
{
Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_(solver), model_(solver.ekf_config())
{
  const auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = yaml["enemy_color"].as<std::string>() == "red" ? red : blue;
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  if (min_detect_count_ < 1 || max_temp_lost_count_ < 0)
    throw std::invalid_argument("invalid tracker timing");
}

bool Tracker::prepare(std::list<Armor> & armors, Time t)
{
  frame_ = {};
  frame_.timestamp = t;
  if (last_timestamp_ && t <= *last_timestamp_) {
    frame_.status = FrameStatus::ignored;
    return false;
  }
  if (last_timestamp_ && t - *last_timestamp_ > std::chrono::milliseconds(100)) state_ = "lost";
  last_timestamp_ = t;

  int id = 0;
  for (auto & armor : armors) armor.observation_id = id++;
  armors.remove_if([&](const Armor & a) {
    return a.color != enemy_color_ || !a.four_plate() || !a.valid_corners();
  });

  // 先按目标优先级，再按归一化画面中心距离排序
  armors.sort([](const Armor & a, const Armor & b) {
    if (a.priority != b.priority) return a.priority < b.priority;
    const cv::Point2f center(.5f, .5f);
    return cv::norm(a.center_norm - center) < cv::norm(b.center_norm - center);
  });
  return true;
}

std::list<Target> Tracker::targets() const
{
  if (state_ == "lost") return {};
  std::list<Target> result{target_};
  result.front().tracking = state_ == "tracking";
  // 双板同时入滤时，两块板都有观测依据，不能用残差排名决定唯一候选。
  for (int id = 0; id < 4; ++id) result.front().observed_[id] = frame_.update.complete(id);
  return result;
}

std::list<Target> Tracker::track(std::list<Armor> & armors, Time t)
{
  if (!prepare(armors, t)) return {};
  if (state_ == "lost") {
    if (!armors.empty()) set_target(armors.front(), t);
  } else {
    update_target(armors, t);
  }
  return targets();
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & queue, std::list<Armor> & armors, Time t)
{
  omniperception::DetectionResult request{{}, t, 0, 0};
  if (!prepare(armors, t)) return {request, std::list<Target>{}};

  const auto * omni = queue.empty() || queue.front().armors.empty() ? nullptr : &queue.front();
  const bool switchable = omni && omni->armors.front().priority < target_.priority;

  if (
    state_ == "lost" ||
    (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority)) {
    if (!armors.empty() && !set_target(armors.front(), t)) state_ = "lost";
  } else if (state_ == "tracking" && switchable && model_.converged()) {
    request = *omni;
    omni_name_ = request.armors.front().name;
    omni_type_ = request.armors.front().type;
    state_ = "switching";
    frame_.status = FrameStatus::switching;
    temp_lost_count_ = 1;
  } else if (state_ == "switching") {
    frame_.status = FrameStatus::switching;
    // 同一优先级可以对应不同车号，只接收侧相机选中的目标。
    const auto found = std::find_if(armors.begin(), armors.end(), [&](const Armor & armor) {
      return armor.name == omni_name_ && armor.type == omni_type_;
    });
    const bool acquired = found != armors.end() && set_target(*found, t);
    if (!acquired && ++temp_lost_count_ > 200) state_ = "lost";
  } else {
    update_target(armors, t);
  }
  return {request, targets()};
}

bool Tracker::set_target(Armor & armor, Time t)
{
  const auto initial = solver_.solve(armor);
  if (!initial) return false;
  model_.reset(*initial, solver_.camera_feature());
  target_ = Target(armor, model_, t, target_.track_id + 1);
  frame_.status = FrameStatus::initialized;
  frame_.update.observation_id[0] = armor.observation_id;
  detect_count_ = 1;
  temp_lost_count_ = 0;
  state_ = detect_count_ >= min_detect_count_ ? "tracking" : "detecting";
  return true;
}

void Tracker::update_target(const std::list<Armor> & armors, Time t)
{
  std::vector<rmcs_ekf::Armor2d> observations;
  observations.reserve(armors.size());
  for (const auto & armor : armors) {
    if (armor.name != target_.name || armor.type != target_.armor_type) continue;
    const auto & p = armor.points;
    observations.push_back({armor.observation_id, p[0], p[1], p[2], p[3]});
  }

  frame_.status = FrameStatus::processed;
  frame_.dt = tools::delta_time(t, target_.time());
  frame_.update = model_.step(frame_.dt, observations, solver_.camera_feature());
  target_.update(model_, t);
  state_machine(frame_.update.accepted() > 0);
}

void Tracker::state_machine(bool found)
{
  if (model_.diverged()) {
    state_ = "lost";
    return;
  }
  if (!found) {
    detect_count_ = 0;
    if (state_ == "detecting" || ++temp_lost_count_ > max_temp_lost_count_)
      state_ = "lost";
    else if (state_ == "tracking")
      state_ = "temp_lost";
    return;
  }
  temp_lost_count_ = 0;
  if (state_ == "temp_lost" || (state_ == "detecting" && ++detect_count_ >= min_detect_count_))
    state_ = "tracking";
}
}  // namespace auto_aim
