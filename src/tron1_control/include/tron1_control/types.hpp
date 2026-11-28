// Plain data types shared by the controllers (no ROS dependency, so they can be unit-tested).
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <string>

namespace tron1_control
{

// limxsdk motor order (see docs/sdk_notes.md).
constexpr int kNumJoints = 8;
constexpr int kWheelL = 3;
constexpr int kWheelR = 7;
inline bool isWheel(int i) { return i == kWheelL || i == kWheelR; }

struct RobotState
{
  Eigen::VectorXd q = Eigen::VectorXd::Zero(kNumJoints);    // joint positions [rad]
  Eigen::VectorXd dq = Eigen::VectorXd::Zero(kNumJoints);   // joint velocities [rad/s]
  Eigen::VectorXd tau = Eigen::VectorXd::Zero(kNumJoints);  // measured torques [Nm]
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();  // IMU: base in world
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();  // IMU angular velocity, body frame [rad/s]
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();   // IMU specific force, body frame [m/s^2]
};

// High-level reference from tron1_planning (/tron1/cmd_vel, /tron1/body_ref).
struct Reference
{
  double vx = 0.0;        // forward velocity [m/s]
  double vy = 0.0;        // lateral velocity [m/s]
  double yaw_rate = 0.0;  // [rad/s]
  double height = 0.0;    // base height [m]; 0 = not set, controller default
};

// Per-joint command; the drive applies kp*(q - q_meas) + kd*(dq - dq_meas) + tau.
struct JointCommand
{
  Eigen::VectorXd q = Eigen::VectorXd::Zero(kNumJoints);
  Eigen::VectorXd dq = Eigen::VectorXd::Zero(kNumJoints);
  Eigen::VectorXd tau = Eigen::VectorXd::Zero(kNumJoints);
  Eigen::VectorXd kp = Eigen::VectorXd::Zero(kNumJoints);
  Eigen::VectorXd kd = Eigen::VectorXd::Zero(kNumJoints);
};

// Linear interpolation of the leg joints from the pose at start() to a target pose.
class LegPoseRamp
{
public:
  void start(const Eigen::VectorXd & q0, double duration)
  {
    q0_ = q0;
    duration_ = duration;
    t_ = 0.0;
  }
  // Advance by dt and return the current leg target (wheel entries are meaningless).
  Eigen::VectorXd next(const Eigen::VectorXd & target, double dt)
  {
    t_ += dt;
    return q0_ + fraction() * (target - q0_);
  }
  // Progress in [0, 1].
  double fraction() const { return duration_ > 0.0 ? std::min(t_ / duration_, 1.0) : 1.0; }
  bool done() const { return fraction() >= 1.0; }

private:
  Eigen::VectorXd q0_ = Eigen::VectorXd::Zero(kNumJoints);
  double duration_ = 0.0, t_ = 0.0;
};

}  // namespace tron1_control
