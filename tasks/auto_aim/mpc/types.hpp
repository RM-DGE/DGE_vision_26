#ifndef AUTO_AIM__MPC__TYPES_HPP
#define AUTO_AIM__MPC__TYPES_HPP

#include <cstdint>
#include <limits>
#include <vector>

namespace auto_aim::mpc
{
using TimeNs = std::int64_t;

enum class Status
{
  not_run,
  ok,
  invalid_config,
  invalid_request,
  reference_unavailable,
  state_unavailable,
  solver_failure,
  timed_out
};

inline const char * to_string(Status status) noexcept
{
  switch (status) {
    case Status::not_run:
      return "not_run";
    case Status::ok:
      return "ok";
    case Status::invalid_config:
      return "invalid_config";
    case Status::invalid_request:
      return "invalid_request";
    case Status::reference_unavailable:
      return "reference_unavailable";
    case Status::state_unavailable:
      return "state_unavailable";
    case Status::solver_failure:
      return "solver_failure";
    case Status::timed_out:
      return "timed_out";
  }
  return "unknown";
}

struct AxisLimits
{
  // Both values are absolute magnitudes in rad/s^2 and rad/s.
  double max_acceleration = 0.0;
  double max_velocity = std::numeric_limits<double>::infinity();
};

struct AxisCost
{
  double angle = 0.0;
  double rate = 0.0;
  double acceleration = 0.0;
};

struct MpcConfig
{
  double dt = 0.01;
  int horizon = 80;
  AxisLimits yaw_limits;
  AxisLimits pitch_limits;
  AxisCost yaw_cost;
  AxisCost pitch_cost;
  double timeout_ms = 5.0;
};

struct GimbalState
{
  bool valid = false;
  TimeNs timestamp_ns = 0;
  double yaw = 0.0;
  double pitch = 0.0;
  double yaw_rate = 0.0;
  double pitch_rate = 0.0;
};

struct ReferenceSample
{
  bool valid = false;
  TimeNs timestamp_ns = 0;
  double yaw = 0.0;
  double pitch = 0.0;
  int armor_id = -1;
};

struct ReferenceTrajectory
{
  TimeNs plan_time_ns = 0;
  std::vector<ReferenceSample> samples;
};

struct MpcRequest
{
  std::uint64_t sequence = 0;
  ReferenceTrajectory reference;
  GimbalState state;
};

struct MpcPlan
{
  bool valid = false;
  Status status = Status::not_run;
  std::uint64_t sequence = 0;
  TimeNs plan_time_ns = 0;
  double yaw = 0.0;
  double pitch = 0.0;
  double yaw_velocity = 0.0;
  double pitch_velocity = 0.0;
  double yaw_acceleration = 0.0;
  double pitch_acceleration = 0.0;
  int armor_id = -1;
  double solve_time_ms = 0.0;
};
}  // namespace auto_aim::mpc

#endif  // AUTO_AIM__MPC__TYPES_HPP
