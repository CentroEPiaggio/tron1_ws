// See wip_model.hpp: WIP parameters from the URDF with Pinocchio.
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <cmath>
#include <stdexcept>

#include "tron1_control/types.hpp"
#include "tron1_control/wip_model.hpp"

namespace tron1_control
{

WipParams computeWipParams(const std::string & urdf_file, const std::vector<std::string> & joint_names,
                           const Eigen::VectorXd & pose, double wheel_radius)
{
  pinocchio::Model model;
  pinocchio::urdf::buildModel(urdf_file, pinocchio::JointModelFreeFlyer(), model);
  pinocchio::Data data(model);

  // Base at the origin with identity orientation, legs at `pose`.
  Eigen::VectorXd q = pinocchio::neutral(model);
  for (int i = 0; i < kNumJoints; ++i) {
    const auto id = model.getJointId(joint_names[i]);
    if (id >= static_cast<pinocchio::JointIndex>(model.njoints)) {
      throw std::runtime_error("joint " + joint_names[i] + " not in " + urdf_file);
    }
    if (!isWheel(i)) {
      q[model.joints[id].idx_q()] = pose[i];
    }
  }
  pinocchio::forwardKinematics(model, data, q);

  // Sum the inertias of all bodies (expressed in the world frame) except the wheels.
  const auto wl = model.getJointId(joint_names[kWheelL]);
  const auto wr = model.getJointId(joint_names[kWheelR]);
  pinocchio::Inertia body = pinocchio::Inertia::Zero();
  pinocchio::Inertia all = pinocchio::Inertia::Zero();
  for (pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>(model.njoints); ++j) {
    const pinocchio::Inertia I = data.oMi[j].act(model.inertias[j]);
    all += I;
    if (j != wl && j != wr) {
      body += I;
    }
  }

  WipParams p;
  p.wheel_radius = wheel_radius;
  p.wheel_mass = model.inertias[wl].mass();
  // Wheel inertia about its axle (joint axis is y in the wheel frame for both wheels).
  p.wheel_inertia = model.inertias[wl].inertia().matrix()(1, 1) +
                    p.wheel_mass * (std::pow(model.inertias[wl].lever().x(), 2) +
                                    std::pow(model.inertias[wl].lever().z(), 2));

  const Eigen::Vector3d axle = 0.5 * (data.oMi[wl].translation() + data.oMi[wr].translation());
  const Eigen::Vector3d com = body.lever() - axle;
  p.body_mass = body.mass();
  p.com_distance = std::hypot(com.x(), com.z());
  p.theta_offset = std::atan2(com.x(), com.z());
  // Pitch inertia about the body CoM (pinocchio stores it about the CoM, here in world axes).
  p.body_pitch_inertia = body.inertia().matrix()(1, 1);
  p.half_track = 0.5 * std::abs(data.oMi[wl].translation().y() - data.oMi[wr].translation().y());
  // Yaw: whole robot about its CoM, plus the wheels spinning in opposite directions.
  p.yaw_inertia = all.inertia().matrix()(2, 2) +
                  2 * p.wheel_inertia * std::pow(p.half_track / wheel_radius, 2);

  // Static leg torques: each wheel axle carries half the weight, tau = -J^T f with f upward.
  // (The contact point is below the axle, so a vertical force has the same effect there.)
  pinocchio::computeJointJacobians(model, data, q);
  const Eigen::Vector3d f(0, 0, 0.5 * all.mass() * 9.81);
  p.leg_gravity_torque = Eigen::VectorXd::Zero(kNumJoints);
  for (int i = 0; i < kNumJoints; ++i) {
    if (isWheel(i)) continue;
    const auto wheel = i < kWheelL ? wl : wr;
    Eigen::Matrix<double, 6, Eigen::Dynamic> J = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, model.nv);
    pinocchio::getJointJacobian(model, data, wheel, pinocchio::LOCAL_WORLD_ALIGNED, J);
    const auto v_idx = model.joints[model.getJointId(joint_names[i])].idx_v();
    p.leg_gravity_torque[i] = -J.block<3, 1>(0, v_idx).dot(f);
  }
  return p;
}

}  // namespace tron1_control
