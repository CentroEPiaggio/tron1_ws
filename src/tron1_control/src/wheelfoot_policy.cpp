// See wheelfoot_policy.hpp. Comments of the form "Python: ..." point at the matching lines of
// the LimX reference (tron1-rl-deploy-python/controllers/WheelfootController.py).
#include "tron1_control/wheelfoot_policy.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>

namespace tron1_control
{

WheelfootPolicyConfig WheelfootPolicyConfig::fromYaml(const std::string & params_file)
{
  const YAML::Node root = YAML::LoadFile(params_file)["PointfootCfg"];
  WheelfootPolicyConfig c;
  c.loop_frequency = root["loop_frequency"].as<int>();

  const auto names = root["joint_names"].as<std::vector<std::string>>();
  if (static_cast<int>(names.size()) != kNumJoints) {
    throw std::runtime_error(params_file + ": expected 8 joint_names");
  }
  c.default_joint_angle.resize(kNumJoints);
  for (int i = 0; i < kNumJoints; ++i) {
    c.default_joint_angle[i] = root["init_state"]["default_joint_angle"][names[i]].as<double>();
  }

  const auto ctl = root["control"];
  c.stiffness = ctl["stiffness"].as<double>();
  c.damping = ctl["damping"].as<double>();
  c.wheel_joint_damping = ctl["wheel_joint_damping"].as<double>();
  c.wheel_joint_torque_limit = ctl["wheel_joint_torque_limit"].as<double>();
  c.action_scale_pos = ctl["action_scale_pos"].as<double>();
  c.decimation = ctl["decimation"].as<int>();
  c.user_torque_limit = ctl["user_torque_limit"].as<double>();

  const auto norm = root["normalization"];
  c.clip_observations = norm["clip_scales"]["clip_observations"].as<double>();
  c.clip_actions = norm["clip_scales"]["clip_actions"].as<double>();
  c.scale_ang_vel = norm["obs_scales"]["ang_vel"].as<double>();
  c.scale_dof_pos = norm["obs_scales"]["dof_pos"].as<double>();
  c.scale_dof_vel = norm["obs_scales"]["dof_vel"].as<double>();

  const auto size = root["size"];
  c.actions_size = size["actions_size"].as<int>();
  c.observations_size = size["observations_size"].as<int>();
  c.commands_size = size["commands_size"].as<int>();
  c.obs_history_length = size["obs_history_length"].as<int>();
  c.jointpos_idxs = size["jointpos_idxs"].as<std::vector<int>>();
  c.encoder_output_size = size["encoder_output_size"].as<int>();

  c.stand_duration = root["stand_mode"]["stand_duration"].as<double>();
  const auto off = root["imu_orientation_offset"];
  c.imu_offset_ypr = {off["yaw"].as<double>(), off["pitch"].as<double>(), off["roll"].as<double>()};
  const auto cmd = root["user_cmd_scales"];
  c.user_cmd_scales = {cmd["lin_vel_x"].as<double>(), cmd["lin_vel_y"].as<double>(),
                       cmd["ang_vel_yaw"].as<double>()};
  return c;
}

// ---------------------------------------------------------------------------------------------

OnnxModel::OnnxModel(Ort::Env & env, const std::string & path)
{
  // Same session options as the LimX reference: single-threaded CPU inference.
  Ort::SessionOptions opts;
  opts.SetIntraOpNumThreads(1);
  opts.SetInterOpNumThreads(1);
  opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
  opts.DisableCpuMemArena();
  opts.DisableMemPattern();
  session_ = Ort::Session(env, path.c_str(), opts);

  Ort::AllocatorWithDefaultOptions alloc;
  input_name_ = session_.GetInputNameAllocated(0, alloc).get();
  output_name_ = session_.GetOutputNameAllocated(0, alloc).get();
  input_shape_ = session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
}

std::vector<float> OnnxModel::run(std::vector<float> input)
{
  // Resolve a dynamic dimension (-1): the batch is 1, the remaining size is the input length.
  std::vector<int64_t> shape = input_shape_;
  int64_t known = 1;
  for (auto d : shape) known *= d > 0 ? d : 1;
  for (auto & d : shape) {
    if (d <= 0) {
      d = static_cast<int64_t>(input.size()) / known;
      known *= d;
    }
  }
  if (known != static_cast<int64_t>(input.size())) {
    throw std::runtime_error("ONNX input size mismatch for " + input_name_);
  }

  const auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  Ort::Value in = Ort::Value::CreateTensor<float>(mem, input.data(), input.size(), shape.data(), shape.size());
  const char * in_names[] = {input_name_.c_str()};
  const char * out_names[] = {output_name_.c_str()};
  auto out = session_.Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, 1);
  const float * data = out[0].GetTensorData<float>();
  return {data, data + out[0].GetTensorTypeAndShapeInfo().GetElementCount()};
}

// ---------------------------------------------------------------------------------------------

WheelfootPolicy::WheelfootPolicy(const std::string & params_file, const std::string & policy_file,
                                 const std::string & encoder_file, bool isaaclab)
: cfg_(WheelfootPolicyConfig::fromYaml(params_file)), isaaclab_(isaaclab)
{
  policy_ = std::make_unique<OnnxModel>(env_, policy_file);
  encoder_ = std::make_unique<OnnxModel>(env_, encoder_file);

  // Python (handle_walk_mode): the hip offsets are forced to zero in WALK mode.
  init_joint_angles_ = cfg_.default_joint_angle;
  init_joint_angles_[1] = 0.0;
  init_joint_angles_[5] = 0.0;
  reset();
}

void WheelfootPolicy::reset()
{
  actions_ = Eigen::VectorXd::Zero(cfg_.actions_size);
  last_actions_ = Eigen::VectorXd::Zero(cfg_.actions_size);
  observations_ = Eigen::VectorXd::Zero(cfg_.observations_size);
  scaled_commands_ = Eigen::VectorXd::Zero(cfg_.commands_size);
  history_ = Eigen::VectorXd::Zero(cfg_.obs_history_length * cfg_.observations_size);
  encoder_out_ = Eigen::VectorXd::Zero(cfg_.encoder_output_size);
  first_obs_ = true;
  loop_count_ = 0;
}

// Python: swap_positions(). Isaac Lab orders joints "breadth first" (abad_L, abad_R, hip_L, ...),
// limxsdk "depth first" (abad_L, hip_L, knee_L, wheel_L, abad_R, ...).
Eigen::VectorXd WheelfootPolicy::swap(const Eigen::VectorXd & v, bool reverse, bool exclude_wheel) const
{
  static const std::vector<int> idx8 = {0, 4, 1, 5, 2, 6, 3, 7};
  static const std::vector<int> idx6 = {0, 3, 1, 4, 2, 5};
  const auto & idx = exclude_wheel ? idx6 : idx8;
  Eigen::VectorXd out = Eigen::VectorXd::Zero(v.size());
  for (size_t i = 0; i < idx.size(); ++i) {
    if (reverse) {
      out[idx[i]] = v[i];
    } else {
      out[i] = v[idx[i]];
    }
  }
  return out;
}

// Python: compute_observation().
void WheelfootPolicy::computeObservation(const RobotState & s, const Eigen::Vector3d & command)
{
  // Gravity direction and angular velocity in the body frame.
  const Eigen::Matrix3d inverse_rot = s.orientation.normalized().toRotationMatrix().transpose();
  Eigen::Vector3d projected_gravity = inverse_rot * Eigen::Vector3d(0, 0, -1);
  Eigen::Vector3d base_ang_vel = s.gyro;

  // IMU mounting offset, ZYX (yaw, pitch, roll). Zero for the official robots.
  const Eigen::Matrix3d rot = (Eigen::AngleAxisd(cfg_.imu_offset_ypr[0], Eigen::Vector3d::UnitZ()) *
                               Eigen::AngleAxisd(cfg_.imu_offset_ypr[1], Eigen::Vector3d::UnitY()) *
                               Eigen::AngleAxisd(cfg_.imu_offset_ypr[2], Eigen::Vector3d::UnitX()))
                                .toRotationMatrix();
  base_ang_vel = rot * base_ang_vel;
  projected_gravity = rot * projected_gravity;

  scaled_commands_ = cfg_.user_cmd_scales.cwiseProduct(command);

  // Joint positions relative to the default pose, without the wheels.
  const Eigen::VectorXd joint_pos_value = (s.q - init_joint_angles_) * cfg_.scale_dof_pos;
  Eigen::VectorXd joint_pos(cfg_.jointpos_idxs.size());
  for (size_t i = 0; i < cfg_.jointpos_idxs.size(); ++i) {
    joint_pos[i] = joint_pos_value[cfg_.jointpos_idxs[i]];
  }
  Eigen::VectorXd joint_vel = s.dq;
  Eigen::VectorXd actions = last_actions_;
  if (isaaclab_) {
    joint_pos = swap(joint_pos, false, true);
    joint_vel = swap(joint_vel, false, false);
    actions = swap(actions, false, false);
  }

  Eigen::VectorXd obs(cfg_.observations_size);
  obs << base_ang_vel * cfg_.scale_ang_vel, projected_gravity, joint_pos, joint_vel * cfg_.scale_dof_vel,
    actions;

  // History buffer (encoder input) holds the unclipped observations, oldest first. On the first
  // call it is filled with the current observation.
  const int n = cfg_.observations_size;
  if (first_obs_) {
    for (int k = 0; k < cfg_.obs_history_length; ++k) history_.segment(k * n, n) = obs;
    first_obs_ = false;
  }
  history_.head(history_.size() - n) = history_.tail(history_.size() - n).eval();
  history_.tail(n) = obs;

  observations_ = obs.cwiseMax(-cfg_.clip_observations).cwiseMin(cfg_.clip_observations);
}

// Python: handle_walk_mode() + update().
JointCommand WheelfootPolicy::step(const RobotState & s, const Eigen::Vector3d & command)
{
  if (loop_count_ % cfg_.decimation == 0) {
    computeObservation(s, command);

    // Python: compute_encoder(), compute_actions().
    const std::vector<float> enc_in(history_.data(), history_.data() + history_.size());
    const auto enc_out = encoder_->run(enc_in);
    encoder_out_ = Eigen::Map<const Eigen::VectorXf>(enc_out.data(), enc_out.size()).cast<double>();

    Eigen::VectorXd policy_in(encoder_out_.size() + observations_.size() + scaled_commands_.size());
    policy_in << encoder_out_, observations_, scaled_commands_;
    const auto out = policy_->run(std::vector<float>(policy_in.data(), policy_in.data() + policy_in.size()));
    actions_ = Eigen::Map<const Eigen::VectorXf>(out.data(), out.size()).cast<double>();
    actions_ = actions_.cwiseMax(-cfg_.clip_actions).cwiseMin(cfg_.clip_actions);
    if (isaaclab_) {
      actions_ = swap(actions_, true, false);  // back to motor order
    }
  }

  // Every tick, the actions are clipped in place so that the torque the drive will compute
  // stays within the configured limits. As in the reference, the clipped value persists in
  // actions_ (and in last_actions_, which goes into the next observation).
  JointCommand cmd;
  for (int i = 0; i < kNumJoints; ++i) {
    if (!isWheel(i)) {
      const double base = s.q[i] - init_joint_angles_[i];
      const double amin = base + (cfg_.damping * s.dq[i] - cfg_.user_torque_limit) / cfg_.stiffness;
      const double amax = base + (cfg_.damping * s.dq[i] + cfg_.user_torque_limit) / cfg_.stiffness;
      actions_[i] = std::max(amin / cfg_.action_scale_pos, std::min(amax / cfg_.action_scale_pos, actions_[i]));
      cmd.q[i] = actions_[i] * cfg_.action_scale_pos + init_joint_angles_[i];
      cmd.kp[i] = cfg_.stiffness;
      cmd.kd[i] = cfg_.damping;
      last_actions_[i] = actions_[i];
    } else {
      const double wd = cfg_.wheel_joint_damping;
      const double amin = s.dq[i] - cfg_.wheel_joint_torque_limit / wd;
      const double amax = s.dq[i] + cfg_.wheel_joint_torque_limit / wd;
      last_actions_[i] = actions_[i];  // the reference stores the wheel action before clipping
      actions_[i] = std::max(amin / wd, std::min(amax / wd, actions_[i]));
      cmd.dq[i] = actions_[i] * wd;
      cmd.kd[i] = wd;
    }
  }
  ++loop_count_;
  return cmd;
}

}  // namespace tron1_control
