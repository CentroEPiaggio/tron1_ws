// wbc_qp: placeholder for whole-body control / MPC. It loads the Pinocchio model so the
// dependency chain is in place, and for now only holds the legs where they are (PD) with the
// wheels damped: the robot is NOT balanced. Replace update() with the QP (e.g. proxsuite,
// installed in the Docker image) when this controller is developed.
#include <pinocchio/parsers/urdf.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "tron1_control/controller_base.hpp"

namespace tron1_control
{

class WbcQp : public ControllerBase
{
public:
  void configure(rclcpp::Node & node, const std::string & prefix, double) override
  {
    const auto urdf = resolvePath(node.declare_parameter<std::string>(
      prefix + "urdf_file", "package://robot_description/pointfoot/WF_TRON1A/urdf/robot.urdf"));
    kp_ = node.declare_parameter<double>(prefix + "kp", 42.0);
    kd_ = node.declare_parameter<double>(prefix + "kd", 2.5);
    pinocchio::urdf::buildModel(urdf, pinocchio::JointModelFreeFlyer(), model_);
    RCLCPP_WARN(node.get_logger(), "wbc_qp is a placeholder (model: %d joints, nv=%d): it does not balance",
                static_cast<int>(model_.njoints), static_cast<int>(model_.nv));
  }

  void start(const RobotState & s) override { hold_ = s.q; }

  JointCommand update(const RobotState &, const Reference &) override
  {
    JointCommand cmd;
    for (int i = 0; i < kNumJoints; ++i) {
      if (isWheel(i)) {
        cmd.kd[i] = kd_;
      } else {
        cmd.q[i] = hold_[i];
        cmd.kp[i] = kp_;
        cmd.kd[i] = kd_;
      }
    }
    return cmd;
  }

private:
  pinocchio::Model model_;
  Eigen::VectorXd hold_ = Eigen::VectorXd::Zero(kNumJoints);
  double kp_ = 0, kd_ = 0;
};

}  // namespace tron1_control

PLUGINLIB_EXPORT_CLASS(tron1_control::WbcQp, tron1_control::ControllerBase)
