// Plugin interface shared by every TRON1 controller.
//
// A controller is a pluginlib class. The controller host (controller_host.cpp) loads the one
// named by its `controller` parameter, calls start() when control is enabled and update() at a
// fixed rate. Controllers never touch ROS topics: same inputs, same outputs, same rate for all.
#pragma once

#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tron1_control/types.hpp"

namespace tron1_control
{

class ControllerBase
{
public:
  virtual ~ControllerBase() = default;

  // Called once after loading. `prefix` is the parameter namespace of this controller
  // (e.g. "rl_policy."), `dt` the control period [s].
  virtual void configure(rclcpp::Node & node, const std::string & prefix, double dt) = 0;

  // Called each time control is enabled, with the current measured state.
  virtual void start(const RobotState & state) = 0;

  // Called every control period. Must return quickly.
  virtual JointCommand update(const RobotState & state, const Reference & ref) = 0;
};

// Resolve "package://<pkg>/<path>" to an absolute path; other strings are returned unchanged.
std::string resolvePath(const std::string & path);

}  // namespace tron1_control
