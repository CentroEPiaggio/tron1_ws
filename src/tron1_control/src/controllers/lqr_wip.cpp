// lqr_wip: LQR on a wheeled inverted pendulum model (wip_model.hpp) for balance, forward
// velocity and yaw rate; the legs are held at a fixed pose by PD plus gravity feed-forward.
// The lateral velocity reference is ignored (a WIP cannot move sideways).
#include <algorithm>
#include <cmath>
#include <pluginlib/class_list_macros.hpp>

#include "tron1_control/controller_base.hpp"
#include "tron1_control/wip_model.hpp"

namespace tron1_control
{

class LqrWip : public ControllerBase
{
public:
  void configure(rclcpp::Node & node, const std::string & prefix, double dt) override
  {
    dt_ = dt;
    const auto urdf = resolvePath(node.declare_parameter<std::string>(
      prefix + "urdf_file", "package://tron1_description/urdf/tron1.urdf"));
    const auto names = node.declare_parameter<std::vector<std::string>>(prefix + "joint_names");
    const auto pose = node.declare_parameter<std::vector<double>>(prefix + "leg_pose", std::vector<double>(kNumJoints, 0.0));
    leg_kp_ = node.declare_parameter<double>(prefix + "leg_kp", 150.0);
    leg_kd_ = node.declare_parameter<double>(prefix + "leg_kd", 4.0);
    ramp_duration_ = node.declare_parameter<double>(prefix + "ramp_duration", 1.0);
    const double wheel_radius = node.declare_parameter<double>(prefix + "wheel_radius", 0.1298);  // tyre torus at zero tilt
    const auto q = node.declare_parameter<std::vector<double>>(prefix + "q_pitch", {1.0, 100.0, 1.0, 10.0});
    const double r = node.declare_parameter<double>(prefix + "r_pitch", 1.0);
    const double q_yaw = node.declare_parameter<double>(prefix + "q_yaw", 1.0);
    const double r_yaw = node.declare_parameter<double>(prefix + "r_yaw", 0.1);
    integral_limit_ = node.declare_parameter<double>(prefix + "integral_limit", 2.0);
    if (names.size() != kNumJoints || pose.size() != kNumJoints || q.size() != 4) {
      throw std::invalid_argument(prefix + "joint_names, leg_pose (8) or q_pitch (4) have the wrong size");
    }
    leg_pose_ = Eigen::Map<const Eigen::VectorXd>(pose.data(), pose.size());

    model_ = computeWipParams(urdf, names, leg_pose_, wheel_radius);
    gains_ = designWipLqr(model_, dt, Eigen::Vector4d(q[0], q[1], q[2], q[3]), r, q_yaw, r_yaw);
    RCLCPP_INFO(node.get_logger(),
                "lqr_wip: M=%.2f kg, l=%.3f m, theta_offset=%.3f rad, I_b=%.3f, I_z=%.3f, d=%.3f m",
                model_.body_mass, model_.com_distance, model_.theta_offset, model_.body_pitch_inertia,
                model_.yaw_inertia, model_.half_track);
    RCLCPP_INFO(node.get_logger(), "lqr_wip: K_pitch=[%.2f %.2f %.2f %.2f], K_yaw=%.2f", gains_.pitch[0],
                gains_.pitch[1], gains_.pitch[2], gains_.pitch[3], gains_.yaw);
  }

  void start(const RobotState & s) override
  {
    ramp_.start(s.q, ramp_duration_);
    velocity_error_integral_ = 0.0;
  }

  JointCommand update(const RobotState & s, const Reference & ref) override
  {
    JointCommand cmd;
    // Legs: PD to the (ramped) pose, gravity feed-forward faded in with the ramp.
    const Eigen::VectorXd q_des = ramp_.next(leg_pose_, dt_);
    for (int i = 0; i < kNumJoints; ++i) {
      if (!isWheel(i)) {
        cmd.q[i] = q_des[i];
        cmd.kp[i] = leg_kp_;
        cmd.kd[i] = leg_kd_;
        cmd.tau[i] = ramp_.fraction() * model_.leg_gravity_torque[i];
      }
    }

    // Pendulum state. Pitch (ZYX) from the IMU, positive = leaning forward, as theta.
    const Eigen::Matrix3d R = s.orientation.normalized().toRotationMatrix();
    const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
    const double theta = pitch + model_.theta_offset;
    const double theta_dot = s.gyro.y();
    // Wheel absolute angle = body pitch + wheel joint angle (both about +y).
    const double v = model_.wheel_radius * (0.5 * (s.dq[kWheelL] + s.dq[kWheelR]) + theta_dot);
    // Anti-windup: bounded integral (otherwise it grows without limit while the robot is down).
    velocity_error_integral_ = std::clamp(velocity_error_integral_ + (v - ref.vx) * dt_,
                                          -integral_limit_, integral_limit_);

    const Eigen::Vector4d x(velocity_error_integral_, theta, theta_dot, v - ref.vx);
    const double tau = -gains_.pitch.dot(x);
    // Yaw rate from the wheels, not the gyro: the legs are a torsional spring between the wheel
    // track and the body (scissoring hips/knees), and feeding back the body rate across it gives
    // a limit cycle in MuJoCo. The body follows the wheels through the damped legs.
    const double yaw_rate = model_.wheel_radius * (s.dq[kWheelR] - s.dq[kWheelL]) / (2.0 * model_.half_track);
    const double tau_diff = -gains_.yaw * (yaw_rate - ref.yaw_rate);  // tau_R - tau_L
    cmd.tau[kWheelL] = 0.5 * (tau - tau_diff);
    cmd.tau[kWheelR] = 0.5 * (tau + tau_diff);
    return cmd;
  }

private:
  WipParams model_;
  WipGains gains_;
  Eigen::VectorXd leg_pose_;
  double dt_ = 0, leg_kp_ = 0, leg_kd_ = 0, ramp_duration_ = 0;
  double velocity_error_integral_ = 0, integral_limit_ = 0;
  LegPoseRamp ramp_;
};

}  // namespace tron1_control

PLUGINLIB_EXPORT_CLASS(tron1_control::LqrWip, tron1_control::ControllerBase)
