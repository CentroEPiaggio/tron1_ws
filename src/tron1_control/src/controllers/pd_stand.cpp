// pd_stand: ramp the legs from the current pose to a target pose and hold it with PD; the
// wheels are only damped. Milestone 2 (stand-up through the bridge) and a safe default.
#include <pluginlib/class_list_macros.hpp>

#include "tron1_control/controller_base.hpp"

namespace tron1_control
{

class PdStand : public ControllerBase
{
public:
  void configure(rclcpp::Node & node, const std::string & prefix, double dt) override
  {
    dt_ = dt;
    const auto target = node.declare_parameter<std::vector<double>>(prefix + "target", std::vector<double>(kNumJoints, 0.0));
    target_ = Eigen::Map<const Eigen::VectorXd>(target.data(), target.size());
    kp_ = node.declare_parameter<double>(prefix + "kp", 42.0);
    kd_ = node.declare_parameter<double>(prefix + "kd", 2.5);
    wheel_kd_ = node.declare_parameter<double>(prefix + "wheel_kd", 0.8);
    duration_ = node.declare_parameter<double>(prefix + "duration", 2.0);
    if (target_.size() != kNumJoints) throw std::invalid_argument(prefix + "target needs 8 values");
  }

  void start(const RobotState & s) override { ramp_.start(s.q, duration_); }

  JointCommand update(const RobotState &, const Reference &) override
  {
    JointCommand cmd;
    const Eigen::VectorXd q_des = ramp_.next(target_, dt_);
    for (int i = 0; i < kNumJoints; ++i) {
      if (isWheel(i)) {
        cmd.kd[i] = wheel_kd_;
      } else {
        cmd.q[i] = q_des[i];
        cmd.kp[i] = kp_;
        cmd.kd[i] = kd_;
      }
    }
    return cmd;
  }

private:
  Eigen::VectorXd target_;
  double dt_ = 0, kp_ = 0, kd_ = 0, wheel_kd_ = 0, duration_ = 0;
  LegPoseRamp ramp_;
};

}  // namespace tron1_control

PLUGINLIB_EXPORT_CLASS(tron1_control::PdStand, tron1_control::ControllerBase)
