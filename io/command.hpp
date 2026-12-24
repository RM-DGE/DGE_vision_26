#ifndef IO__COMMAND_HPP
#define IO__COMMAND_HPP

namespace io
{
struct Command
{
  bool control;
  bool shoot;
  double yaw;
  double pitch;
  double horizon_distance = 0;  // 无人机专有
  double yaw_vel = 0, pitch_vel = 0;  // rad/s，与角度指令同向
  double yaw_acc = 0, pitch_acc = 0;  // rad/s²
};

}  // namespace io

#endif  // IO__COMMAND_HPP