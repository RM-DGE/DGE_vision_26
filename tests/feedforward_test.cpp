#include <cmath>
#include <iostream>
#include <stdexcept>

#include "io/serial/cboard_protocol.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace
{
void require(bool value, const char * message)
{
  if (!value) throw std::runtime_error(message);
}

void missing_speed(const std::string & config)
{
  auto_aim::Aimer aimer(config);
  const auto target = auto_aim::Target::synthetic(3, 0, .25, .08);
  const auto valid = aimer.aim({target}, target.time(), 24.5, false);
  require(valid.control && aimer.fire_plan().control_point.valid, "fixture creates a valid plan");
  const auto idle = aimer.aim({target}, target.time(), 0, false);
  require(
    !idle.control && !idle.shoot && !aimer.fire_plan().control_point.valid &&
      !aimer.debug_aim_point.valid,
    "missing speed clears the control plan");
}

void wire_format()
{
  io::Command cmd{true, false, .1, -.2};
  cmd.yaw_vel = 1.5;
  cmd.pitch_vel = -2.5;
  cmd.yaw_acc = 35;
  cmd.pitch_acc = -40;
  const std::vector<std::uint8_t> expected{
    0xcc, 1, 0, 0xe8, 0x03, 0x30, 0xf8, 0xdc, 0x05, 0x3c, 0xf6, 0xac, 0x0d, 0x60, 0xf0, 0xee};
  require(io::CBoardProtocol::encode_control(cmd) == expected, "control field order and scales");
  cmd.yaw_vel = 100;
  cmd.pitch_acc = -400;
  const auto clipped = io::CBoardProtocol::encode_control(cmd);
  require(
    clipped[7] == 0xff && clipped[8] == 0x7f && clipped[13] == 1 && clipped[14] == 0x80,
    "feedforward saturates without wrapping");
  cmd.control = false;
  const auto off = io::CBoardProtocol::encode_control(cmd);
  for (int i = 7; i < 15; ++i) require(off[i] == 0, "disabled feedforward");
}

void feedforward_precision(const std::string & config)
{
  auto_aim::Aimer aimer(config);
  const auto base = auto_aim::Target::synthetic(3.0, 10.0, 0.25, 0.0);
  int count = 0;
  for (int i = 0; i < 640; ++i) {
    const auto target = base.at(i * 0.001);
    const auto cmd = aimer.aim({target}, target.time(), 14.5, false);
    if (!cmd.control) continue;
    if (std::abs(aimer.debug_aim_point.xyza.w()) > 0.35) continue;
    require(cmd.yaw_vel < -0.5 && std::abs(cmd.yaw_acc) < 8, "flight iteration discontinuity");
    ++count;
  }
  require(count > 0, "spin feedforward samples");
  const auto lost = aimer.aim({}, {}, 14.5, false);
  require(
    !lost.control && !lost.yaw_vel && !lost.pitch_vel && !lost.yaw_acc && !lost.pitch_acc,
    "lost target clears feedforward");
}

void integrated_plan(const std::string & config)
{
  auto_aim::Aimer aimer(config);
  for (double w : {5.0, -5.0, 13.0, -13.0}) {
    aimer.reset();
    const auto base = auto_aim::Target::synthetic(3.0, w, 0.25, 0.08);
    bool moving = false;
    int valid_plans = 0;
    for (int i = 0; i < 160; ++i) {
      const auto target = base.at(0.01 * i);
      const auto cmd = aimer.aim({target}, target.time(), 24.5, false);
      if (!cmd.control) continue;
      ++valid_plans;
      const auto & plan = aimer.fire_plan();
      require(plan.control_point.valid, "command must have a valid plan");
      require(
        std::isfinite(cmd.yaw_vel) && std::isfinite(cmd.pitch_vel) &&
          std::isfinite(cmd.yaw_acc) && std::isfinite(cmd.pitch_acc),
        "finite feedforward");
      require(cmd.yaw_vel * w < 0, "front plate direction");
      moving |= std::abs(cmd.pitch_vel) > 1e-5 && std::abs(cmd.pitch_acc) > 1e-5;
      const int id = plan.control_point.armor_id;
      require(id >= 0 && id < 4, "one physical plate");
      const auto plates = target.at(plan.control_hit_dt).xyza_list();
      require(
        (plates.at(id) - plan.control_point.xyza).norm() < 1e-8,
        "control point matches the selected plate at hit time");
    }
    require(valid_plans > 0 && moving, "spin produces moving plans");
  }
  aimer.aim({}, {}, 24.5, false);
  require(!aimer.fire_plan().control_point.valid && !aimer.debug_aim_point.valid, "lost target clears plan");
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
  run("CBoard feedforward bytes", wire_format);
  run("feedforward precision", [&] { feedforward_precision(config); });
  run("missing speed", [&] { missing_speed(config); });
  run("selected plate and hit time", [&] { integrated_plan(config); });
  return failures ? 1 : 0;
}
