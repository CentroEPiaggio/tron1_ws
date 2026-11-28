// C++ port of the "WALK" mode of the LimX wheel-foot deploy controller
// (tron1-rl-deploy-python/controllers/WheelfootController.py): observation, history buffer,
// encoder + policy inference with ONNX Runtime, action clipping and joint commands.
// No ROS here, so it can be unit-tested against the Python reference (test/).
#pragma once

#include <onnxruntime_cxx_api.h>

#include <memory>
#include <string>
#include <vector>

#include "tron1_control/types.hpp"

namespace tron1_control
{

// Values read from the LimX params.yaml (key names kept from that file).
struct WheelfootPolicyConfig
{
  int loop_frequency = 500;
  Eigen::VectorXd default_joint_angle;  // init_state.default_joint_angle, motor order
  double stiffness = 0, damping = 0, wheel_joint_damping = 0, wheel_joint_torque_limit = 0;
  double action_scale_pos = 0, user_torque_limit = 0;
  int decimation = 10;
  double clip_observations = 100, clip_actions = 100;
  double scale_ang_vel = 0, scale_dof_pos = 0, scale_dof_vel = 0;
  int actions_size = 8, observations_size = 28, commands_size = 3, obs_history_length = 10;
  int encoder_output_size = 3;
  std::vector<int> jointpos_idxs;  // leg joints in the observation
  double stand_duration = 1.0;
  Eigen::Vector3d imu_offset_ypr = Eigen::Vector3d::Zero();  // yaw, pitch, roll [rad]
  Eigen::Vector3d user_cmd_scales = Eigen::Vector3d::Ones();  // lin_vel_x, lin_vel_y, ang_vel_yaw

  static WheelfootPolicyConfig fromYaml(const std::string & params_file);
};

// Thin wrapper around an ONNX session with one input and one output.
class OnnxModel
{
public:
  OnnxModel(Ort::Env & env, const std::string & path);
  std::vector<float> run(std::vector<float> input);

private:
  Ort::Session session_{nullptr};
  std::string input_name_, output_name_;
  std::vector<int64_t> input_shape_;
};

class WheelfootPolicy
{
public:
  // isaaclab = true for policies trained in Isaac Lab (joint order swap), false for Isaac Gym.
  WheelfootPolicy(const std::string & params_file, const std::string & policy_file,
                  const std::string & encoder_file, bool isaaclab);

  // Clear actions, history and tick counter (the next step() runs the policy).
  void reset();

  // One control tick (1/loop_frequency s). `command` = (vx, vy, yaw_rate), unscaled.
  JointCommand step(const RobotState & state, const Eigen::Vector3d & command);

  const WheelfootPolicyConfig & config() const { return cfg_; }
  // Last observation fed to the policy (after clipping), for tests and logging.
  const Eigen::VectorXd & observation() const { return observations_; }
  const Eigen::VectorXd & actions() const { return actions_; }

private:
  void computeObservation(const RobotState & state, const Eigen::Vector3d & command);
  Eigen::VectorXd swap(const Eigen::VectorXd & v, bool reverse, bool exclude_wheel) const;

  WheelfootPolicyConfig cfg_;
  bool isaaclab_;
  Ort::Env env_{ORT_LOGGING_LEVEL_WARNING, "wheelfoot_policy"};
  std::unique_ptr<OnnxModel> policy_, encoder_;

  Eigen::VectorXd init_joint_angles_;  // action offset used in WALK mode
  Eigen::VectorXd actions_, last_actions_, observations_, scaled_commands_, history_;
  Eigen::VectorXd encoder_out_;
  bool first_obs_ = true;
  long loop_count_ = 0;
};

}  // namespace tron1_control
