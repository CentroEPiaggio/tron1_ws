// See wip_model.hpp. Pure Eigen, no ROS, no Pinocchio.
#include "tron1_control/wip_model.hpp"

#include <stdexcept>

namespace tron1_control
{

Eigen::MatrixXd dlqr(const Eigen::MatrixXd & A, const Eigen::MatrixXd & B, const Eigen::MatrixXd & Q,
                     const Eigen::MatrixXd & R)
{
  // Fixed-point iteration of the discrete Riccati equation.
  Eigen::MatrixXd P = Q;
  for (int it = 0; it < 100000; ++it) {
    const Eigen::MatrixXd K = (R + B.transpose() * P * B).ldlt().solve(B.transpose() * P * A);
    const Eigen::MatrixXd P_next = Q + A.transpose() * P * (A - B * K);
    if ((P_next - P).cwiseAbs().maxCoeff() < 1e-9 * (1.0 + P.cwiseAbs().maxCoeff())) {
      return K;
    }
    P = P_next;
  }
  throw std::runtime_error("dlqr: Riccati iteration did not converge");
}

WipGains designWipLqr(const WipParams & p, double dt, const Eigen::Vector4d & q_pitch, double r_pitch,
                      double q_yaw, double r_yaw)
{
  constexpr double g = 9.81;
  const double M = p.body_mass, l = p.com_distance, r = p.wheel_radius;

  // Mass matrix of [x, theta] and input / gravity columns (see wip_model.hpp).
  Eigen::Matrix2d mass;
  mass << M + 2 * p.wheel_mass + 2 * p.wheel_inertia / (r * r), M * l,
          M * l, p.body_pitch_inertia + M * l * l;
  const Eigen::Matrix2d inv = mass.inverse();
  const Eigen::Vector2d acc_theta = inv * Eigen::Vector2d(0, M * g * l);  // [x'', theta''] per theta
  const Eigen::Vector2d acc_tau = inv * Eigen::Vector2d(1 / r, -1);       // [x'', theta''] per tau

  // s = [p, theta, theta_dot, v]
  Eigen::Matrix4d A = Eigen::Matrix4d::Zero();
  A(0, 3) = 1;
  A(1, 2) = 1;
  A(2, 1) = acc_theta[1];
  A(3, 1) = acc_theta[0];
  Eigen::Vector4d B(0, 0, acc_tau[1], acc_tau[0]);

  WipGains gains;
  gains.pitch = dlqr(Eigen::Matrix4d::Identity() + A * dt, B * dt, q_pitch.asDiagonal().toDenseMatrix(),
                     Eigen::Matrix<double, 1, 1>(r_pitch));

  // Yaw rate: psi_dot' = d / (r I_z) * (tau_R - tau_L)
  Eigen::Matrix<double, 1, 1> Ay(1.0), By(dt * p.half_track / (r * p.yaw_inertia));
  gains.yaw = dlqr(Ay, By, Eigen::Matrix<double, 1, 1>(q_yaw), Eigen::Matrix<double, 1, 1>(r_yaw))(0, 0);
  return gains;
}

}  // namespace tron1_control
