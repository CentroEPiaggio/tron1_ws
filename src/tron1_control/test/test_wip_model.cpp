// WIP model: parameters from the URDF are physically sensible and the LQR stabilizes the
// linearized model. (Balancing in MuJoCo is checked in simulation, see README.)
#include <gtest/gtest.h>

#include "tron1_control/types.hpp"
#include "tron1_control/wip_model.hpp"

using namespace tron1_control;

TEST(WipModel, DlqrDoubleIntegrator)
{
  const double dt = 0.01;
  Eigen::Matrix2d A;
  A << 1, dt, 0, 1;
  Eigen::Vector2d B(0, dt);
  const Eigen::MatrixXd K = dlqr(A, B, Eigen::Matrix2d::Identity(), Eigen::Matrix<double, 1, 1>(1.0));
  const Eigen::Matrix2d Acl = A - B * K;
  EXPECT_LT(Acl.eigenvalues().cwiseAbs().maxCoeff(), 1.0);
}

TEST(WipModel, ParamsAndClosedLoop)
{
  const std::vector<std::string> names = {"abad_L_Joint", "hip_L_Joint", "knee_L_Joint", "wheel_L_Joint",
                                          "abad_R_Joint", "hip_R_Joint", "knee_R_Joint", "wheel_R_Joint"};
  const WipParams p = computeWipParams(WF_TRON1A_URDF, names, Eigen::VectorXd::Zero(kNumJoints), 0.127);

  // URDF: 22.3 kg total, of which 2 x 1.08 kg wheels; CoM well above the axle.
  EXPECT_NEAR(p.body_mass + 2 * p.wheel_mass, 22.3, 0.2);
  EXPECT_NEAR(p.wheel_mass, 1.08, 1e-6);
  EXPECT_GT(p.com_distance, 0.3);
  EXPECT_LT(std::abs(p.theta_offset), 0.2);
  EXPECT_GT(p.body_pitch_inertia, 0.0);
  EXPECT_NEAR(p.half_track, 0.148, 0.01);
  // The knees carry the weight: opposite signs left/right (mirrored axes), magnitude of a few Nm.
  EXPECT_GT(std::abs(p.leg_gravity_torque[2]), 5.0);
  EXPECT_NEAR(p.leg_gravity_torque[2], -p.leg_gravity_torque[6], 1e-6);

  const double dt = 0.002;
  const WipGains g = designWipLqr(p, dt, Eigen::Vector4d(10, 100, 1, 10), 1.0, 1.0, 0.1);
  // Rebuild the discrete model to check the closed loop.
  const double M = p.body_mass, l = p.com_distance, r = p.wheel_radius;
  Eigen::Matrix2d mass;
  mass << M + 2 * p.wheel_mass + 2 * p.wheel_inertia / (r * r), M * l, M * l, p.body_pitch_inertia + M * l * l;
  const Eigen::Vector2d at = mass.inverse() * Eigen::Vector2d(0, M * 9.81 * l);
  const Eigen::Vector2d au = mass.inverse() * Eigen::Vector2d(1 / r, -1);
  Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
  A(0, 3) += dt;
  A(1, 2) += dt;
  A(2, 1) += at[1] * dt;
  A(3, 1) += at[0] * dt;
  const Eigen::Vector4d B(0, 0, au[1] * dt, au[0] * dt);
  const Eigen::Matrix4d Acl = A - B * g.pitch;
  EXPECT_LT(Acl.eigenvalues().cwiseAbs().maxCoeff(), 1.0);
  EXPECT_LT(g.pitch[1], 0.0);  // tau = -K x: leaning forward must give a forward (positive) torque
  EXPECT_GT(g.yaw, 0.0);
}
