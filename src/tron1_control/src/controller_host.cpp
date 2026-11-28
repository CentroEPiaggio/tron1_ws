// tron1_control: controller host. Loads one controller plugin (parameter `controller`, a
// pluginlib class name), feeds it the robot state and the high-level reference, and publishes
// its joint commands at a fixed rate. Control runs only while enabled (/tron1/control/enable);
// when disabled nothing is published and the bridge watchdog switches the robot to damping.
#include <memory>
#include <pluginlib/class_loader.hpp>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tron1_control/controller_base.hpp"
#include "tron1_msgs/msg/joint_command.hpp"

namespace tron1_control
{

class ControllerHost : public rclcpp::Node
{
public:
  explicit ControllerHost(const rclcpp::NodeOptions & options)
  : Node("tron1_control", options),
    loader_("tron1_control", "tron1_control::ControllerBase")
  {
    const auto plugin = declare_parameter<std::string>("controller", "tron1_control::PdStand");
    const double rate = declare_parameter<double>("rate_hz", 500.0);
    enabled_ = declare_parameter<bool>("autostart", false);
    joint_names_ = declare_parameter<std::vector<std::string>>("joint_names");
    if (joint_names_.size() != kNumJoints) throw std::invalid_argument("joint_names needs 8 entries");
    dt_ = 1.0 / rate;

    // The controller reads its own parameters from the "params." namespace.
    controller_ = loader_.createSharedInstance(plugin);
    controller_->configure(*this, "params.", dt_);
    RCLCPP_INFO(get_logger(), "Controller %s at %.0f Hz (%s)", plugin.c_str(), rate,
                enabled_ ? "enabled" : "disabled until /tron1/control/enable");

    cmd_pub_ = create_publisher<tron1_msgs::msg::JointCommand>("/tron1/joint_command", rclcpp::SensorDataQoS());
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/tron1/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (m->position.size() != kNumJoints || m->velocity.size() != kNumJoints) return;
        state_.q = Eigen::Map<const Eigen::VectorXd>(m->position.data(), kNumJoints);
        state_.dq = Eigen::Map<const Eigen::VectorXd>(m->velocity.data(), kNumJoints);
        if (m->effort.size() == kNumJoints) {
          state_.tau = Eigen::Map<const Eigen::VectorXd>(m->effort.data(), kNumJoints);
        }
        have_joints_ = true;
      });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/tron1/imu", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
        const auto & o = m->orientation;
        state_.orientation = Eigen::Quaterniond(o.w, o.x, o.y, o.z);
        state_.gyro = {m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z};
        state_.acc = {m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z};
        have_imu_ = true;
      });
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/tron1/cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        ref_.vx = m->linear.x;
        ref_.vy = m->linear.y;
        ref_.yaw_rate = m->angular.z;
      });
    body_ref_sub_ = create_subscription<geometry_msgs::msg::Pose>(
      "/tron1/body_ref", 10, [this](geometry_msgs::msg::Pose::ConstSharedPtr m) { ref_.height = m->position.z; });

    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "/tron1/control/enable",
      [this](std_srvs::srv::SetBool::Request::ConstSharedPtr req, std_srvs::srv::SetBool::Response::SharedPtr res) {
        if (req->data && !enabled_) need_start_ = true;
        enabled_ = req->data;
        res->success = true;
        res->message = enabled_ ? "control enabled" : "control disabled";
        RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
      });

    timer_ = create_wall_timer(std::chrono::duration<double>(dt_), [this]() { step(); });
  }

private:
  void step()
  {
    if (!enabled_ || !have_joints_ || !have_imu_) return;
    if (need_start_) {
      controller_->start(state_);
      need_start_ = false;
    }
    const auto t0 = now();
    const JointCommand c = controller_->update(state_, ref_);
    if ((now() - t0).seconds() > dt_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Controller update longer than the period");
    }

    tron1_msgs::msg::JointCommand msg;
    msg.header.stamp = now();
    msg.name = joint_names_;
    msg.q.assign(c.q.data(), c.q.data() + kNumJoints);
    msg.dq.assign(c.dq.data(), c.dq.data() + kNumJoints);
    msg.tau.assign(c.tau.data(), c.tau.data() + kNumJoints);
    msg.kp.assign(c.kp.data(), c.kp.data() + kNumJoints);
    msg.kd.assign(c.kd.data(), c.kd.data() + kNumJoints);
    cmd_pub_->publish(msg);
  }

  pluginlib::ClassLoader<ControllerBase> loader_;
  std::shared_ptr<ControllerBase> controller_;
  std::vector<std::string> joint_names_;
  double dt_ = 0.002;
  bool enabled_ = false, need_start_ = true, have_joints_ = false, have_imu_ = false;
  RobotState state_;
  Reference ref_;

  rclcpp::Publisher<tron1_msgs::msg::JointCommand>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr body_ref_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace tron1_control

RCLCPP_COMPONENTS_REGISTER_NODE(tron1_control::ControllerHost)
