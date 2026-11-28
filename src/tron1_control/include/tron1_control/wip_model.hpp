// Wheeled inverted pendulum (WIP) model of TRON1 with fixed legs, and its LQR design.
//
// Planar model, linearized about upright (derivation in docs/architecture.md):
//   generalized coordinates: x (axle position), theta (lean of the body CoM from vertical,
//   positive forward, i.e. same sign as the IMU pitch); input: total wheel torque tau.
//     (M + 2 m_w + 2 I_w / r^2) x''  + M l theta''           = tau / r
//      M l x''                        + (I_b + M l^2) theta''  - M g l theta = -tau
//   LQR state s = [p, theta, theta_dot, v - v_ref], with v = x' and p = integral of (v - v_ref):
//   the integral removes the steady velocity error caused by CoM model errors.
// Yaw is decoupled: I_z psi'' = d (tau_R - tau_L) / r, LQR state [psi_dot - psi_dot_ref].
// The legs are held by PD plus a static feed-forward that carries the body weight.
#pragma once

#include <Eigen/Dense>
#include <string>
#include <vector>

namespace tron1_control
{

struct WipParams
{
  double body_mass = 0;           // M: everything except the two wheels [kg]
  double body_pitch_inertia = 0;  // I_b: about the body CoM, pitch axis [kg m^2]
  double com_distance = 0;        // l: wheel axle -> body CoM [m]
  double theta_offset = 0;        // lean of the body CoM when the IMU pitch is zero [rad]
  double wheel_mass = 0;          // m_w: one wheel [kg]
  double wheel_inertia = 0;       // I_w: one wheel, about its axle [kg m^2]
  double wheel_radius = 0;        // r [m]
  double half_track = 0;          // d: half the distance between the wheels [m]
  double yaw_inertia = 0;         // I_z: whole robot about the vertical, incl. wheel spin [kg m^2]
  Eigen::VectorXd leg_gravity_torque;  // joint torques holding the robot's weight, motor order [Nm]
};

// Compute the parameters from the URDF with Pinocchio, with the legs at `pose` (motor order,
// wheel entries ignored). Implemented in wip_params.cpp.
WipParams computeWipParams(const std::string & urdf_file, const std::vector<std::string> & joint_names,
                           const Eigen::VectorXd & pose, double wheel_radius);

// Infinite-horizon discrete LQR: returns K for u = -K x.
Eigen::MatrixXd dlqr(const Eigen::MatrixXd & A, const Eigen::MatrixXd & B, const Eigen::MatrixXd & Q,
                     const Eigen::MatrixXd & R);

struct WipGains
{
  Eigen::RowVector4d pitch;  // tau = -pitch * [p, theta, theta_dot, v - v_ref]
  double yaw = 0;            // tau_R - tau_L = -yaw * (psi_dot - psi_dot_ref)
};

// Discretize (forward Euler at dt) and design both LQRs.
WipGains designWipLqr(const WipParams & p, double dt, const Eigen::Vector4d & q_pitch, double r_pitch,
                      double q_yaw, double r_yaw);

}  // namespace tron1_control
