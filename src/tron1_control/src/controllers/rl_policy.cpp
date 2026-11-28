// rl_policy: ONNX policy trained in Isaac Lab, with the LimX observation/action conventions
// (WheelfootPolicy). A short stand phase (as in the LimX deploy code) precedes the policy.
#include <cmath>
#include <memory>
#include <pluginlib/class_list_macros.hpp>

#include "tron1_control/controller_base.hpp"
#include "tron1_control/wheelfoot_policy.hpp"

namespace tron1_control
{

class RlPolicy : public ControllerBase
{
public:
  void configure(rclcpp::Node & node, const std::string & prefix, double dt) override
  {
    dt_ = dt;
    // policy_dir holds params.yaml, policy.onnx and encoder.onnx (LimX layout).
    const std::string dir = resolvePath(node.declare_parameter<std::string>(
      prefix + "policy_dir", "package://tron1_control/policies/wf_tron1a_isaaclab"));
    const std::string rl_type = node.declare_parameter<std::string>(prefix + "rl_type", "isaaclab");
    if (rl_type != "isaaclab" && rl_type != "isaacgym") {
      throw std::invalid_argument(prefix + "rl_type must be isaaclab or isaacgym");
    }
    policy_ = std::make_unique<WheelfootPolicy>(dir + "/params.yaml", dir + "/policy.onnx",
                                                dir + "/encoder.onnx", rl_type == "isaaclab");
    const auto & cfg = policy_->config();
    // The decimation in params.yaml assumes this rate (500 Hz -> policy at 50 Hz).
    if (std::abs(dt * cfg.loop_frequency - 1.0) > 1e-6) {
      throw std::invalid_argument("rl_policy needs the control rate to be loop_frequency = " +
                                  std::to_string(cfg.loop_frequency) + " Hz");
    }

    // Stand phase: the LimX code ramps to the default pose with the hips at -0.9 / 0.9.
    std::vector<double> stand_default(cfg.default_joint_angle.data(), cfg.default_joint_angle.data() + kNumJoints);
    stand_default[1] = -0.9;
    stand_default[5] = 0.9;
    const auto pose = node.declare_parameter<std::vector<double>>(prefix + "stand_pose", stand_default);
    stand_pose_ = Eigen::Map<const Eigen::VectorXd>(pose.data(), pose.size());
    stand_duration_ = node.declare_parameter<double>(prefix + "stand_duration", cfg.stand_duration);
  }

  void start(const RobotState & s) override
  {
    policy_->reset();
    ramp_.start(s.q, stand_duration_);
  }

  JointCommand update(const RobotState & s, const Reference & ref) override
  {
    if (ramp_.done()) {
      return policy_->step(s, Eigen::Vector3d(ref.vx, ref.vy, ref.yaw_rate));
    }
    const auto & cfg = policy_->config();
    JointCommand cmd;
    const Eigen::VectorXd q_des = ramp_.next(stand_pose_, dt_);
    for (int i = 0; i < kNumJoints; ++i) {
      if (isWheel(i)) {
        cmd.kd[i] = cfg.wheel_joint_damping;
      } else {
        cmd.q[i] = q_des[i];
        cmd.kp[i] = cfg.stiffness;
        cmd.kd[i] = cfg.damping;
      }
    }
    return cmd;
  }

private:
  std::unique_ptr<WheelfootPolicy> policy_;
  Eigen::VectorXd stand_pose_;
  double dt_ = 0, stand_duration_ = 0;
  LegPoseRamp ramp_;
};

}  // namespace tron1_control

PLUGINLIB_EXPORT_CLASS(tron1_control::RlPolicy, tron1_control::ControllerBase)
