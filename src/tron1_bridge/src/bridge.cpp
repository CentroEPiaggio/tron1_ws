// tron1_bridge: the only node that talks to limxsdk.
//
// limxsdk -> ROS : /tron1/joint_states, /tron1/imu, /tron1/robot_joy, /diagnostics
// ROS -> limxsdk : /tron1/joint_command, after the safety filter (safety.hpp)
//
// Safety:
//  - watchdog: while no command has arrived for watchdog_timeout_ms, a damping command is sent
//    instead (this is also the state at start-up). Forwarding resumes when commands resume.
//  - e-stop: /tron1/estop, the robot remote L1+X combo, joint positions beyond the limits, or
//    an EtherCAT/IMU error latch damping until /tron1/bridge/reset is called.
//  - real backend: commands are forwarded only after the robot reports calibration OK.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "limxsdk/pointfoot.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tron1_bridge/safety.hpp"
#include "tron1_msgs/msg/joint_command.hpp"

namespace tron1_bridge
{

using namespace std::chrono_literals;

class Bridge : public rclcpp::Node
{
public:
  explicit Bridge(const rclcpp::NodeOptions & options)
  : Node("tron1_bridge", options)
  {
    // ---- Parameters ----
    backend_ = declare_parameter<std::string>("backend", "sim");
    if (backend_ != "sim" && backend_ != "real") {
      throw std::invalid_argument("backend must be 'sim' or 'real'");
    }
    std::string robot_ip = declare_parameter<std::string>("robot_ip", "");
    if (robot_ip.empty()) {
      robot_ip = backend_ == "sim" ? "127.0.0.1" : "10.192.1.2";  // defaults from the SDK docs
    }
    const auto robot_type = declare_parameter<std::string>("robot_type", "WF_TRON1A");
    joint_names_ = declare_parameter<std::vector<std::string>>("joint_names");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "limx_imu");
    const double watchdog_ms = declare_parameter<double>("watchdog_timeout_ms", 50.0);
    damping_kd_ = declare_parameter<double>("damping_kd", 1.0);
    limits_.q_min = declare_parameter<std::vector<double>>("q_min");
    limits_.q_max = declare_parameter<std::vector<double>>("q_max");
    limits_.tau_max = declare_parameter<std::vector<double>>("tau_max");
    limits_.kp_max = declare_parameter<double>("kp_max", 60.0);
    limits_.kd_max = declare_parameter<double>("kd_max", 5.0);
    limit_margin_ = declare_parameter<double>("limit_margin", 0.1);
    const auto estop_buttons = declare_parameter<std::vector<int64_t>>("remote_estop_buttons", {4, 2});
    remote_estop_buttons_.assign(estop_buttons.begin(), estop_buttons.end());

    n_ = joint_names_.size();
    for (const auto * v : {&limits_.q_min, &limits_.q_max, &limits_.tau_max}) {
      if (v->size() != n_) {
        throw std::invalid_argument("q_min, q_max and tau_max must have one entry per joint");
      }
    }
    watchdog_timeout_ = rclcpp::Duration::from_seconds(watchdog_ms * 1e-3);
    calibrated_ = backend_ == "sim";  // the simulator publishes no calibration diagnostics

    // ---- ROS interfaces ----
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/tron1/joint_states", rclcpp::SensorDataQoS());
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/tron1/imu", rclcpp::SensorDataQoS());
    joy_pub_ = create_publisher<sensor_msgs::msg::Joy>("/tron1/robot_joy", 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    cmd_sub_ = create_subscription<tron1_msgs::msg::JointCommand>(
      "/tron1/joint_command", rclcpp::SensorDataQoS(),
      [this](tron1_msgs::msg::JointCommand::ConstSharedPtr msg) { onCommand(*msg); });
    estop_sub_ = create_subscription<std_msgs::msg::Empty>(
      "/tron1/estop", 10, [this](std_msgs::msg::Empty::ConstSharedPtr) { latchEstop("/tron1/estop"); });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/tron1/bridge/reset",
      [this](std_srvs::srv::Trigger::Request::ConstSharedPtr, std_srvs::srv::Trigger::Response::SharedPtr res) {
        estop_ = false;
        res->success = true;
        res->message = "e-stop cleared";
        RCLCPP_WARN(get_logger(), "E-stop cleared");
      });

    // ---- limxsdk ----
    // PointFoot::init() reads ROBOT_TYPE from the environment (see docs/sdk_notes.md).
    setenv("ROBOT_TYPE", robot_type.c_str(), 0);
    robot_ = limxsdk::PointFoot::getInstance();
    if (!robot_->init(robot_ip)) {
      throw std::runtime_error("limxsdk init failed for " + robot_ip);
    }
    if (robot_->getMotorNumber() != n_) {
      throw std::runtime_error("joint_names has " + std::to_string(n_) + " entries, robot has " +
                               std::to_string(robot_->getMotorNumber()) + " motors");
    }
    state_ = limxsdk::RobotState(n_);
    RCLCPP_INFO(get_logger(), "Connected to %s (%s backend, ROBOT_TYPE=%s)", robot_ip.c_str(),
                backend_.c_str(), getenv("ROBOT_TYPE"));

    // SDK callbacks run on SDK threads; they only copy data and publish.
    robot_->subscribeRobotState([this](const limxsdk::RobotStateConstPtr & msg) { onRobotState(*msg); });
    robot_->subscribeImuData([this](const limxsdk::ImuDataConstPtr & msg) { onImu(*msg); });
    robot_->subscribeSensorJoy([this](const limxsdk::SensorJoyConstPtr & msg) { onRemote(*msg); });
    robot_->subscribeDiagnosticValue([this](const limxsdk::DiagnosticValueConstPtr & msg) { onDiagnostic(*msg); });

    // Watchdog at 500 Hz: sends damping whenever the normal command path is not active.
    watchdog_timer_ = create_wall_timer(2ms, [this]() { onWatchdog(); });
    status_timer_ = create_wall_timer(1s, [this]() { publishStatus(); });
  }

private:
  // ---------------- ROS -> robot ----------------
  void onCommand(const tron1_msgs::msg::JointCommand & msg)
  {
    if (msg.q.size() != n_ || msg.dq.size() != n_ || msg.tau.size() != n_ || msg.kp.size() != n_ ||
        msg.kd.size() != n_)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Malformed joint command ignored");
      return;
    }
    last_cmd_time_ = now();
    if (!commandsAllowed()) {
      return;  // the watchdog keeps sending damping
    }
    limxsdk::RobotCmd cmd(n_);
    for (size_t i = 0; i < n_; ++i) {
      cmd.q[i] = msg.q[i];
      cmd.dq[i] = msg.dq[i];
      cmd.tau[i] = msg.tau[i];
      cmd.Kp[i] = msg.kp[i];
      cmd.Kd[i] = msg.kd[i];
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      applySafety(cmd, state_, limits_);
    }
    send(cmd);
    active_ = true;
  }

  void onWatchdog()
  {
    const bool fresh = last_cmd_time_.nanoseconds() > 0 && (now() - last_cmd_time_) < watchdog_timeout_;
    if (fresh && commandsAllowed()) {
      return;
    }
    if (active_) {
      RCLCPP_WARN(get_logger(), "Switching to damping (%s)", estop_ ? "e-stop" : "no fresh commands");
      active_ = false;
    }
    send(dampingCommand(n_, damping_kd_));
  }

  bool commandsAllowed() const { return calibrated_ && !estop_; }

  void send(limxsdk::RobotCmd cmd)
  {
    cmd.stamp = static_cast<uint64_t>(now().nanoseconds());
    robot_->publishRobotCmd(cmd);
  }

  void latchEstop(const std::string & reason)
  {
    if (!estop_.exchange(true)) {
      RCLCPP_ERROR(get_logger(), "E-STOP latched: %s. Call /tron1/bridge/reset to clear.", reason.c_str());
    }
  }

  // ---------------- robot -> ROS ----------------
  void onRobotState(const limxsdk::RobotState & s)
  {
    if (s.q.size() != n_) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_ = s;
    }
    // Joint limit check (joints with huge limits, i.e. the wheels, never trigger).
    for (size_t i = 0; i < n_; ++i) {
      if (s.q[i] < limits_.q_min[i] - limit_margin_ || s.q[i] > limits_.q_max[i] + limit_margin_) {
        latchEstop(joint_names_[i] + " beyond its position limit");
      }
    }
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();  // ROS clock, so all topics share one time base (see sdk_notes)
    msg.name = joint_names_;
    msg.position.assign(s.q.begin(), s.q.end());
    msg.velocity.assign(s.dq.begin(), s.dq.end());
    msg.effort.assign(s.tau.begin(), s.tau.end());
    joint_state_pub_->publish(msg);
  }

  void onImu(const limxsdk::ImuData & imu)
  {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = now();
    msg.header.frame_id = imu_frame_;
    // limxsdk quaternion order is (w, x, y, z).
    msg.orientation.w = imu.quat[0];
    msg.orientation.x = imu.quat[1];
    msg.orientation.y = imu.quat[2];
    msg.orientation.z = imu.quat[3];
    msg.angular_velocity.x = imu.gyro[0];
    msg.angular_velocity.y = imu.gyro[1];
    msg.angular_velocity.z = imu.gyro[2];
    msg.linear_acceleration.x = imu.acc[0];
    msg.linear_acceleration.y = imu.acc[1];
    msg.linear_acceleration.z = imu.acc[2];
    imu_pub_->publish(msg);
  }

  // Robot remote (real robot only): republished for teleop, and L1+X is always an e-stop.
  void onRemote(const limxsdk::SensorJoy & joy)
  {
    sensor_msgs::msg::Joy msg;
    msg.header.stamp = now();
    msg.axes.assign(joy.axes.begin(), joy.axes.end());
    msg.buttons.assign(joy.buttons.begin(), joy.buttons.end());
    joy_pub_->publish(msg);

    bool combo = !remote_estop_buttons_.empty();
    for (int b : remote_estop_buttons_) {
      combo = combo && b < static_cast<int>(joy.buttons.size()) && joy.buttons[b] == 1;
    }
    if (combo) {
      latchEstop("robot remote stop combo");
    }
  }

  void onDiagnostic(const limxsdk::DiagnosticValue & d)
  {
    if (d.name == "calibration") {
      calibrated_ = backend_ == "sim" || d.code == 0;  // same rule as the LimX deploy code
    }
    if ((d.name == "ethercat" || d.name == "imu") && d.level == limxsdk::DiagnosticValue::ERROR) {
      latchEstop(d.name + " error: " + d.message);
    }
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.level = static_cast<uint8_t>(d.level);  // OK=0, WARN=1, ERROR=2 in both APIs
    st.name = "tron1/" + d.name;
    st.message = d.message;
    st.values.resize(1);
    st.values[0].key = "code";
    st.values[0].value = std::to_string(d.code);
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  void publishStatus()
  {
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "tron1/bridge";
    st.hardware_id = backend_;
    if (estop_) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      st.message = "e-stop latched";
    } else if (!calibrated_) {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = "waiting for calibration";
    } else {
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = active_ ? "forwarding commands" : "damping (no commands)";
    }
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  // Parameters
  std::string backend_, imu_frame_;
  std::vector<std::string> joint_names_;
  size_t n_ = 0;
  SafetyLimits limits_;
  double damping_kd_ = 1.0, limit_margin_ = 0.1;
  std::vector<int> remote_estop_buttons_;
  rclcpp::Duration watchdog_timeout_{0, 0};

  // State shared between SDK threads and the ROS executor
  limxsdk::PointFoot * robot_ = nullptr;
  std::mutex state_mutex_;
  limxsdk::RobotState state_;
  std::atomic<bool> estop_{false}, calibrated_{false}, active_{false};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Joy>::SharedPtr joy_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<tron1_msgs::msg::JointCommand>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estop_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_, status_timer_;
};

}  // namespace tron1_bridge

RCLCPP_COMPONENTS_REGISTER_NODE(tron1_bridge::Bridge)
