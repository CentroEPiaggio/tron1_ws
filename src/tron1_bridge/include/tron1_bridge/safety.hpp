// Safety filter applied by the bridge to every command before it reaches limxsdk.
#pragma once

#include <algorithm>
#include <vector>

#include "limxsdk/datatypes.h"

namespace tron1_bridge
{

struct SafetyLimits
{
  std::vector<double> q_min, q_max;  // joint position limits [rad]
  std::vector<double> tau_max;       // torque cap per joint [Nm]
  double kp_max = 0.0;               // gain caps
  double kd_max = 0.0;
};

// Clamp gains and position targets, then shrink the targets so that the torque the drive
// computes from the current state, kp*(q - q_meas) + kd*(dq - dq_meas) + tau, stays within
// +-tau_max. Same idea as the action clipping in the LimX deploy code, applied to every
// controller. The torque bound is applied last, so it always holds at this instant.
inline void applySafety(limxsdk::RobotCmd & cmd, const limxsdk::RobotState & state,
                        const SafetyLimits & lim)
{
  for (size_t i = 0; i < cmd.q.size(); ++i) {
    const float t = static_cast<float>(lim.tau_max[i]);
    cmd.Kp[i] = std::clamp(cmd.Kp[i], 0.0f, static_cast<float>(lim.kp_max));
    cmd.Kd[i] = std::clamp(cmd.Kd[i], 0.0f, static_cast<float>(lim.kd_max));
    cmd.q[i] = std::clamp(cmd.q[i], static_cast<float>(lim.q_min[i]), static_cast<float>(lim.q_max[i]));
    cmd.tau[i] = std::clamp(cmd.tau[i], -t, t);

    if (cmd.Kp[i] > 0.0f) {
      // Solve |kp*(q - q_meas) + rest| <= t for q.
      const float rest = cmd.Kd[i] * (cmd.dq[i] - state.dq[i]) + cmd.tau[i];
      cmd.q[i] = std::clamp(cmd.q[i], state.q[i] + (-t - rest) / cmd.Kp[i],
                            state.q[i] + (t - rest) / cmd.Kp[i]);
    } else if (cmd.Kd[i] > 0.0f) {
      // Velocity-controlled joint (wheels): solve |kd*(dq - dq_meas) + tau| <= t for dq.
      cmd.dq[i] = std::clamp(cmd.dq[i], state.dq[i] + (-t - cmd.tau[i]) / cmd.Kd[i],
                             state.dq[i] + (t - cmd.tau[i]) / cmd.Kd[i]);
    }
  }
}

// Pure damping command: no stiffness, no feed-forward. Used by the watchdog and the e-stop.
inline limxsdk::RobotCmd dampingCommand(size_t n, double kd)
{
  limxsdk::RobotCmd cmd(static_cast<int>(n));
  std::fill(cmd.Kd.begin(), cmd.Kd.end(), static_cast<float>(kd));
  return cmd;
}

}  // namespace tron1_bridge
