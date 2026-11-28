#include <gtest/gtest.h>

#include "tron1_bridge/safety.hpp"

using tron1_bridge::applySafety;

namespace
{
tron1_bridge::SafetyLimits limits()
{
  tron1_bridge::SafetyLimits l;
  l.q_min = {-1.0, -1e6};
  l.q_max = {1.0, 1e6};
  l.tau_max = {10.0, 5.0};
  l.kp_max = 50.0;
  l.kd_max = 3.0;
  return l;
}

// Torque the drive would compute right now.
float torque(const limxsdk::RobotCmd & c, const limxsdk::RobotState & s, size_t i)
{
  return c.Kp[i] * (c.q[i] - s.q[i]) + c.Kd[i] * (c.dq[i] - s.dq[i]) + c.tau[i];
}
}  // namespace

TEST(Safety, PositionTargetBoundedByTorqueCap)
{
  limxsdk::RobotState s(2);
  limxsdk::RobotCmd c(2);
  c.q[0] = 0.9;  // far from q_meas = 0 with kp = 40 -> 36 Nm requested
  c.Kp[0] = 40.0;
  c.Kd[0] = 2.0;
  applySafety(c, s, limits());
  EXPECT_NEAR(torque(c, s, 0), 10.0, 1e-5);
}

TEST(Safety, PositionLimitAndGains)
{
  limxsdk::RobotState s(2);
  s.q[0] = 0.95;
  limxsdk::RobotCmd c(2);
  c.q[0] = 2.0;
  c.Kp[0] = 500.0;  // above kp_max
  c.Kd[0] = -1.0;   // negative gains are not allowed
  applySafety(c, s, limits());
  EXPECT_FLOAT_EQ(c.Kp[0], 50.0f);
  EXPECT_FLOAT_EQ(c.Kd[0], 0.0f);
  EXPECT_LE(c.q[0], 1.0f);
}

TEST(Safety, VelocityControlledWheel)
{
  limxsdk::RobotState s(2);
  s.dq[1] = 1.0;
  limxsdk::RobotCmd c(2);
  c.dq[1] = 100.0;
  c.Kd[1] = 0.8;
  c.tau[1] = 20.0;  // clamped to 5 first
  applySafety(c, s, limits());
  EXPECT_NEAR(torque(c, s, 1), 5.0, 1e-5);
}
