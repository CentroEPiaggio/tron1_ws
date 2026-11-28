// Compares the C++ WheelfootPolicy with the LimX Python reference controller, tick by tick,
// on the inputs recorded in reference_walk.yaml (see gen_reference.py).
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include "tron1_control/wheelfoot_policy.hpp"

using tron1_control::WheelfootPolicy;

namespace
{
Eigen::VectorXd vec(const YAML::Node & n)
{
  const auto v = n.as<std::vector<double>>();
  return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size());
}

void expectNear(const Eigen::VectorXd & a, const Eigen::VectorXd & b, double tol, const std::string & what)
{
  ASSERT_EQ(a.size(), b.size()) << what;
  for (int i = 0; i < a.size(); ++i) {
    EXPECT_NEAR(a[i], b[i], tol) << what << "[" << i << "]";
  }
}
}  // namespace

TEST(WheelfootPolicy, MatchesLimxReference)
{
  const std::string dir = std::string(TRON1_CONTROL_SOURCE_DIR) + "/policies/wf_tron1a_isaaclab/";
  WheelfootPolicy policy(dir + "params.yaml", dir + "policy.onnx", dir + "encoder.onnx", true);

  const YAML::Node ticks = YAML::LoadFile(std::string(TRON1_CONTROL_SOURCE_DIR) + "/test/reference_walk.yaml")["ticks"];
  ASSERT_GT(ticks.size(), 20u);

  for (size_t k = 0; k < ticks.size(); ++k) {
    const auto & t = ticks[k];
    tron1_control::RobotState s;
    s.q = vec(t["q"]);
    s.dq = vec(t["dq"]);
    const Eigen::VectorXd quat = vec(t["quat_wxyz"]);
    s.orientation = Eigen::Quaterniond(quat[0], quat[1], quat[2], quat[3]);
    s.gyro = vec(t["gyro"]);
    const Eigen::Vector3d command = vec(t["command"]);

    const auto cmd = policy.step(s, command);
    const std::string tick = "tick " + std::to_string(k) + " ";

    if (t["policy_tick"].as<bool>()) {
      expectNear(policy.observation(), vec(t["observation"]), 1e-5, tick + "observation");
    }
    // The reference command is stored as float32 by limxsdk.
    expectNear(cmd.q, vec(t["cmd"]["q"]), 1e-4, tick + "q");
    expectNear(cmd.dq, vec(t["cmd"]["dq"]), 1e-4, tick + "dq");
    expectNear(cmd.tau, vec(t["cmd"]["tau"]), 1e-6, tick + "tau");
    expectNear(cmd.kp, vec(t["cmd"]["Kp"]), 1e-6, tick + "kp");
    expectNear(cmd.kd, vec(t["cmd"]["Kd"]), 1e-6, tick + "kd");
  }
}
