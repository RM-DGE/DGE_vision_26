#ifndef AUTO_AIM__MPC__CONTROLLER_HPP
#define AUTO_AIM__MPC__CONTROLLER_HPP

#include "types.hpp"

namespace auto_aim::mpc
{
// Pure, synchronous, per-request MPC facade.
//
// The implementation will live in controller.cpp. A request is accepted only when
// its reference and measured gimbal state are complete and consistent; otherwise
// plan() returns valid == false with an explicit status and no partial plan.
class MpcController
{
public:
  explicit MpcController(const MpcConfig & config);

  MpcPlan plan(const MpcRequest & request);

  const MpcConfig & config() const noexcept { return config_; }

private:
  MpcConfig config_;
};
}  // namespace auto_aim::mpc

#endif  // AUTO_AIM__MPC__CONTROLLER_HPP
