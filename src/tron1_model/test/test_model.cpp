// tron1_model (thunder, body twist) against Pinocchio's free-flyer on the same URDF.
// Body twist is Pinocchio's own convention: v_pin = [twist_base; dq], a_pin = [acc_base; ddq], no conversion.
#include <array>
#include <cstdio>
#include <fstream>
#include <memory>
#include <random>
#include <regex>
#include <sstream>
#include <string>

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "thunder_tron1.h"

namespace {

constexpr double kTol = 1e-9;
// tyre (torus), as in config/tron1.yaml and tron1_description const.xacro
constexpr double kRadius = 0.1298, kCrown = 0.023, kOffset = 0.0077;
const std::array<std::string, 8> kJoints = {"abad_L_Joint", "hip_L_Joint", "knee_L_Joint", "wheel_L_Joint",
                                            "abad_R_Joint", "hip_R_Joint", "knee_R_Joint", "wheel_R_Joint"};

struct State {
	Eigen::Matrix<double,7,1> pose;
	Eigen::Matrix<double,8,1> q, dq, ddq;
	Eigen::Matrix<double,6,1> twist, acc;
	Eigen::VectorXd q_pin, v_pin, a_pin;
};

State random_state(std::mt19937& gen){
	std::uniform_real_distribution<double> U(-1.0, 1.0);
	std::normal_distribution<double> N(0.0, 1.0);
	State s;
	Eigen::Vector4d quat(N(gen), N(gen), N(gen), N(gen));
	s.pose << U(gen), U(gen), U(gen), quat.normalized();
	for (int i=0; i<8; i++) { s.q(i) = U(gen); s.dq(i) = N(gen); s.ddq(i) = N(gen); }
	for (int i=0; i<6; i++) { s.twist(i) = N(gen); s.acc(i) = N(gen); }
	s.q_pin.resize(15); s.q_pin << s.pose, s.q;		// all TRON1 joints are revolute (nq = 1 each)
	s.v_pin.resize(14); s.v_pin << s.twist, s.dq;
	s.a_pin.resize(14); s.a_pin << s.acc, s.ddq;
	return s;
}

void set_state(thunder_tron1& model, const State& s){
	model.set_pose_base(s.pose); model.set_q(s.q); model.set_dq(s.dq); model.set_ddq(s.ddq);
	model.set_twist_base(s.twist); model.set_acc_base(s.acc);
}

double max_err(const Eigen::MatrixXd& a, const Eigen::MatrixXd& b){ return (a - b).cwiseAbs().maxCoeff(); }

// the URDF without comments and without the folder of the meshes (an absolute path: it changes when the workspace moves)
std::string comparable_urdf(const std::string& xml){
	const std::string no_comments = std::regex_replace(xml, std::regex("<!--[\\s\\S]*?-->"), "");
	return std::regex_replace(no_comments, std::regex("file://[^\"]*/meshes/"), "meshes/");
}

class Tron1Model : public ::testing::Test {
protected:
	void SetUp() override {
		pinocchio::urdf::buildModel(TRON1_URDF, pinocchio::JointModelFreeFlyer(), pin_model);
		pin_data = std::make_unique<pinocchio::Data>(pin_model);
	}
	pinocchio::Model pin_model;
	std::unique_ptr<pinocchio::Data> pin_data;
	thunder_tron1 model;
};

}  // namespace

TEST_F(Tron1Model, SameJointsAsPinocchio){
	ASSERT_EQ(pin_model.nq, 15);
	ASSERT_EQ(pin_model.nv, 14);
	for (size_t i=0; i<kJoints.size(); i++) EXPECT_EQ(pin_model.names[i+2], kJoints[i]);	// after universe, root_joint
}

TEST_F(Tron1Model, Dynamics){
	std::mt19937 gen(1);
	auto& d = *pin_data;
	for (int trial=0; trial<20; trial++){
		const State s = random_state(gen);
		set_state(model, s);
		Eigen::MatrixXd M = pinocchio::crba(pin_model, d, s.q_pin);
		M.triangularView<Eigen::StrictlyLower>() = M.transpose().triangularView<Eigen::StrictlyLower>();
		const Eigen::VectorXd G = pinocchio::computeGeneralizedGravity(pin_model, d, s.q_pin);
		const Eigen::VectorXd Cdq = pinocchio::nonLinearEffects(pin_model, d, s.q_pin, s.v_pin) - G;
		const Eigen::MatrixXd C = pinocchio::computeCoriolisMatrix(pin_model, d, s.q_pin, s.v_pin);
		const Eigen::VectorXd tau = pinocchio::rnea(pin_model, d, s.q_pin, s.v_pin, s.a_pin);
		EXPECT_LT(max_err(model.get_M(), M), kTol) << "M, trial " << trial;
		EXPECT_LT(max_err(model.get_G(), G), kTol) << "G, trial " << trial;
		EXPECT_LT(max_err(model.get_Cdq(), Cdq), kTol) << "Cdq, trial " << trial;
		EXPECT_LT(max_err(model.get_C(), C), kTol) << "C, trial " << trial;
		EXPECT_LT(max_err(model.get_tau(), tau), kTol) << "tau, trial " << trial;
	}
}

TEST_F(Tron1Model, WheelKinematicsAndContacts){
	std::mt19937 gen(2);
	auto& d = *pin_data;
	const auto lwa = pinocchio::LOCAL_WORLD_ALIGNED;
	for (int trial=0; trial<20; trial++){
		const State s = random_state(gen);
		set_state(model, s);
		pinocchio::forwardKinematics(pin_model, d, s.q_pin, s.v_pin);
		pinocchio::computeJointJacobians(pin_model, d, s.q_pin);
		pinocchio::computeJointJacobiansTimeVariation(pin_model, d, s.q_pin, s.v_pin);
		pinocchio::updateFramePlacements(pin_model, d);
		struct Wheel { std::string frame; Eigen::MatrixXd J, J_dot, J_c, J_c_dot; Eigen::Vector3d p_c; };
		const std::array<Wheel, 2> wheels = {{
			{"wheel_L_Link", model.get_J_wheel_L_Link(), model.get_J_wheel_L_Link_dot(), model.get_J_contact_wheel_L_Link(),
			 model.get_J_contact_wheel_L_Link_dot(), model.get_p_contact_wheel_L_Link()},
			{"wheel_R_Link", model.get_J_wheel_R_Link(), model.get_J_wheel_R_Link_dot(), model.get_J_contact_wheel_R_Link(),
			 model.get_J_contact_wheel_R_Link_dot(), model.get_p_contact_wheel_R_Link()}}};
		for (const auto& w : wheels){
			const auto fid = pin_model.getFrameId(w.frame);
			Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, 14), J_dot = Eigen::MatrixXd::Zero(6, 14);
			pinocchio::getFrameJacobian(pin_model, d, fid, lwa, J);
			pinocchio::getFrameJacobianTimeVariation(pin_model, d, fid, lwa, J_dot);
			EXPECT_LT(max_err(w.J, J), kTol) << w.frame << " J, trial " << trial;
			EXPECT_LT(max_err(w.J_dot, J_dot), kTol) << w.frame << " J_dot, trial " << trial;

			// contact point: lowest point of the torus, c + o a + (R - rho) d - rho z, d the direction of the wheel plane
			// closest to -z; J_contact u = velocity of the wheel point at the contact
			const auto& oMf = d.oMf[fid];
			const Eigen::Vector3d axis = oMf.rotation().col(1), z = Eigen::Vector3d::UnitZ();
			const Eigen::Vector3d dn = (-z + z.dot(axis)*axis).normalized();
			const double offset = (w.frame == "wheel_L_Link") ? kOffset : -kOffset;
			const Eigen::Vector3d r = w.p_c - oMf.translation();
			EXPECT_LT(max_err(r, offset*axis + (kRadius - kCrown)*dn - kCrown*z), kTol) << w.frame;
			const pinocchio::Motion v = pinocchio::getFrameVelocity(pin_model, d, fid, lwa);
			const Eigen::Vector3d v_point = v.linear() + v.angular().cross(r);
			EXPECT_LT(max_err(w.J_c*s.v_pin, v_point), kTol) << w.frame << " J_contact u, trial " << trial;
		}
	}
}

TEST(Tron1ModelSource, UrdfMatchesTheDescription){
	// the model was generated from config/tron1.urdf: it must still be the expansion of tron1_description's xacro
	const std::string xacro = ament_index_cpp::get_package_share_directory("tron1_description") + "/urdf/tron1.urdf.xacro";
	struct Close { void operator()(FILE* f) const { pclose(f); } };
	std::unique_ptr<FILE, Close> pipe(popen(("xacro " + xacro).c_str(), "r"));
	ASSERT_TRUE(pipe) << "cannot run xacro";
	std::string current;
	std::array<char, 4096> buffer;
	while (size_t n = fread(buffer.data(), 1, buffer.size(), pipe.get())) current.append(buffer.data(), n);
	std::ifstream file(TRON1_URDF);
	std::stringstream used;
	used << file.rdbuf();
	EXPECT_EQ(comparable_urdf(current), comparable_urdf(used.str()))
		<< "tron1_description changed: run Tron1/generate_tron1_model.bash to regenerate the model";
}
