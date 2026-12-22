#include "tasks/auto_aim/fire_control.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

#include "tasks/auto_aim/aimer.hpp"
#include "tasks/auto_aim/shooter.hpp"

namespace
{
void require(bool value, const char * message)
{
  if (!value) throw std::runtime_error(message);
}
auto_aim::FireControlConfig strong_config()
{
  auto_aim::FireControlConfig config;
  config.max_yaw_speed = 100.0;
  config.max_yaw_acc = 10000.0;
  config.mode_min_dwell = 0.04;
  return config;
}
void reference_formula()
{
  auto_aim::FireControlConfig config;
  config.max_yaw_speed = 10.0;
  require(
    std::abs(auto_aim::tracking_half_window(3.0, 0.25, 5.0, config) - 0.5491763452037934) < 1e-10,
    "RMCS acceleration-limited reference");
  config.max_yaw_speed = 3.0;
  require(
    std::abs(auto_aim::tracking_half_window(3.0, 0.25, 5.0, config) - 0.5475797338407818) < 1e-10,
    "RMCS speed-limited reference");
  require(
    auto_aim::tracking_half_window(3.0, 0.25, 5.0, config) ==
      auto_aim::tracking_half_window(3.0, 0.25, -5.0, config),
    "rotation direction must not change capacity");
  require(std::isinf(auto_aim::tracking_half_window(3.0, 0.25, 0.0, config)), "static unlimited");
  config.max_yaw_speed = config.max_yaw_acc = 0.01;
  require(auto_aim::tracking_half_window(3.0, 0.25, 5.0, config) == 0.0, "no stable segment");
}
void lock_and_dwell()
{
  using auto_aim::FireMode;
  const auto now = std::chrono::steady_clock::time_point{};
  const auto base = auto_aim::Target::synthetic(3.0, 1.0, 0.25, 0.08);
  auto config = strong_config();
  auto_aim::FireControl selector(config);
  const auto first = selector.select(base.at(0.60), now);
  const auto second = selector.select(base.at(0.77), now + std::chrono::milliseconds(10));
  require(
    first.mode == FireMode::track && second.plate_id == first.plate_id,
    "two visible plates must retain the locked plate");
  const auto exited = selector.select(base.at(0.80), now + std::chrono::milliseconds(20));
  require(exited.plate_id != first.plate_id, "dwell must not retain an out-of-window plate");

  config.max_half_window = 20.0 * M_PI / 180.0;
  auto_aim::FireControl narrow(config);
  require(narrow.select(base.at(0.78), now).mode == FireMode::boundary, "empty window waits");
  require(
    narrow.select(base, now + std::chrono::milliseconds(10)).mode == FireMode::boundary,
    "boundary minimum dwell");
  require(
    narrow.select(base, now + std::chrono::milliseconds(50)).mode == FireMode::track,
    "boundary can capture after dwell");

  auto_aim::FireControl reacquired(config);
  reacquired.select(base.at(.78), now);
  auto next = base;
  next.track_id = base.track_id + 1;
  require(
    reacquired.select(next, now + std::chrono::milliseconds(10)).mode == FireMode::track,
    "a new track with the same armor name must start without the previous mode dwell");
}
void center_hysteresis()
{
  using auto_aim::FireMode;
  const auto now = std::chrono::steady_clock::time_point{};
  auto_aim::FireControl selector(strong_config());
  const auto target = [](double w) { return auto_aim::Target::synthetic(3.0, w, 0.25, 0.08); };
  require(selector.select(target(13.0), now).mode == FireMode::center, "high speed degrades");
  require(
    selector.select(target(9.0), now + std::chrono::milliseconds(10)).mode == FireMode::center,
    "center minimum dwell");
  require(
    selector.select(target(11.0), now + std::chrono::milliseconds(60)).mode == FireMode::center,
    "speed hysteresis retains center");
  require(
    selector.select(target(9.0), now + std::chrono::milliseconds(100)).mode == FireMode::track,
    "lower speed restores tracking");
  auto config = strong_config();
  config.max_yaw_speed = config.max_yaw_acc = 0.01;
  auto_aim::FireControl weak(config);
  require(weak.select(target(5.0), now).mode == FireMode::boundary, "zero window first waits");
  require(
    weak.select(target(5.0), now + std::chrono::milliseconds(100)).mode == FireMode::center,
    "persistent zero window degrades");
  weak.reset();
  require(weak.select(target(0.0), now).mode == FireMode::track, "reset clears dwell history");
}
void virtual_shooting(const std::string & config)
{
  auto_aim::Shooter shooter(config);
  auto_aim::FirePlan plan;
  plan.valid = true;
  plan.mode = auto_aim::FireMode::boundary;
  plan.control_point = {true, {4.0, 0.0, 0.0, 0.0}, -1};
  const io::Command cmd{true, false, 0.0, 0.0};
  require(!shooter.shoot(cmd, plan, Eigen::Vector3d::Zero()), "virtual point alone cannot fire");
  auto_aim::FireCandidate candidate;
  candidate.armor = {true, {4.0, 0.0, 0.0, 0.0}, 0};
  candidate.yaw = 0.1;
  plan.candidates = {candidate};
  require(!shooter.shoot(cmd, plan, Eigen::Vector3d::Zero()), "plate not on waiting ray");
  plan.candidates.front().yaw = 0.0;
  require(shooter.shoot(cmd, plan, Eigen::Vector3d::Zero()), "real plate crossing aligned ray");
  for (auto mode : {auto_aim::FireMode::boundary, auto_aim::FireMode::center}) {
    plan.mode = mode;
    require(!shooter.shoot(cmd, plan, Eigen::Vector3d(0.1, 0.0, 0.0)), "actual yaw must align");
    plan.candidates.front().pitch = 0.1;
    require(!shooter.shoot(cmd, plan, Eigen::Vector3d::Zero()), "crossing must match plate height");
    plan.candidates.front().pitch = 0.0;
  }
}
void missing_speed(const std::string & config)
{
  auto_aim::Aimer aimer(config);
  const auto target = auto_aim::Target::synthetic(3, 0, .25, .08);
  const auto valid = aimer.aim({target}, target.time(), 24.5, false);
  require(valid.control && aimer.fire_plan().valid, "fixture creates a valid plan");
  const auto idle = aimer.aim({target}, target.time(), 0, false);
  require(
    !idle.control && !idle.shoot && !aimer.fire_plan().valid &&
      aimer.fire_plan().candidates.empty() && !aimer.debug_aim_point.valid,
    "missing speed clears the control plan and candidates");
}

void integrated_plan(const std::string & config)
{
  auto_aim::Aimer aimer(config);
  for (double w : {5.0, -5.0, 13.0, -13.0}) {
    aimer.reset();
    const auto base = auto_aim::Target::synthetic(3.0, w, 0.25, 0.08);
    bool boundary_seen = false;
    int valid_plans = 0;
    int center_group = -1;
    for (int i = 0; i < 160; ++i) {
      const auto target = base.at(0.01 * i);
      const auto cmd = aimer.aim({target}, target.time(), 24.5, false);
      if (!cmd.control) continue;
      ++valid_plans;
      const auto & plan = aimer.fire_plan();
      require(plan.valid && plan.control_point.valid, "command must have a valid plan");
      boundary_seen |= plan.mode == auto_aim::FireMode::boundary;
      if (std::abs(w) > 12.0) require(plan.mode == auto_aim::FireMode::center, "high speed center");
      if (plan.mode != auto_aim::FireMode::track)
        require(plan.control_point.armor_id == -1, "virtual point must not claim a real plate ID");
      if (plan.mode == auto_aim::FireMode::boundary) {
        const double expected = w < 0.0 ? plan.half_window : -plan.half_window;
        require(
          std::abs(
            auto_aim::fire_plate_angle(target.at(plan.control_hit_dt), plan.control_point.xyza) -
            expected) < 1e-8,
          "waiting point must stay on the incoming boundary");
      }
      if (plan.mode == auto_aim::FireMode::center) {
        if (center_group < 0) center_group = plan.height_group;
        require(plan.height_group == center_group, "center must retain its height group");
      }
      for (const auto & candidate : plan.candidates) {
        if (plan.mode == auto_aim::FireMode::center)
          require(
            candidate.armor.armor_id % 2 == center_group, "center candidates match height group");
        const auto plates = target.at(candidate.hit_dt).xyza_list();
        require(
          (plates.at(candidate.armor.armor_id) - candidate.armor.xyza).norm() < 1e-8,
          "candidate geometry must use its own hit time");
      }
    }
    require(valid_plans > 0, "each rotation direction and mode must produce valid plans");
    if (std::abs(w) < 12.0) require(boundary_seen, "spin must include boundary waiting");
  }
  aimer.aim({}, {}, 24.5, false);
  require(!aimer.fire_plan().valid && !aimer.debug_aim_point.valid, "lost target clears plan");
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
  run("RMCS reference formula", reference_formula);
  run("plate lock and mode dwell", lock_and_dwell);
  run("center hysteresis and zero window", center_hysteresis);
  run("virtual-point firing gates", [&] { virtual_shooting(config); });
  run("missing speed", [&] { missing_speed(config); });
  run("integrated plan and candidate timing", [&] { integrated_plan(config); });
  return failures ? 1 : 0;
}
