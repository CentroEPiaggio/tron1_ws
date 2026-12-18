#include "thunder_tron1.h"
#include "tron1_gen.h"


thunder_tron1::thunder_tron1(){
	acc_base << 0, 0, 0, 0, 0, 0;
	acc_base_r << 0, 0, 0, 0, 0, 0;
	d3q << 0, 0, 0, 0, 0, 0, 0, 0;
	d4q << 0, 0, 0, 0, 0, 0, 0, 0;
	ddq << 0, 0, 0, 0, 0, 0, 0, 0;
	ddqr << 0, 0, 0, 0, 0, 0, 0, 0;
	dq << 0, 0, 0, 0, 0, 0, 0, 0;
	dqr << 0, 0, 0, 0, 0, 0, 0, 0;
	jerk_base << 0, 0, 0, 0, 0, 0;
	lambda_contact << 0, 0, 0, 0, 0, 0;
	par_REG << 9.5850000000000009, 0.43860960000000004, 0.0013419, -1.5717483000000001, 0.39784595309999998, 0.00047353365600000003, 0.10010731820800001, 0.38844751052999998, 0.00019276676199999999, 0.119015505162, 1.4690000000000001, -0.10249213, 0.065796510000000002, 0.00083733000000000006, 0.0045028869610000011, 0.0049884025027000008, 4.5320514099999997e-05, 0.0095106031882000001, -3.8484010700000008e-05, 0.012178821593000001, 2.2999999999999998, -0.06598699999999999, -0.10970999999999999, -0.091815999999999981, 0.025835741719999999, -0.0015005498999999995, -0.011866731039999998, 0.02841174175, -0.002177223199999999, 0.01646052403, 1.49, 0.17750369999999999, 0.016479400000000002, -0.30340870000000003, 0.075198175745000012, -0.0023986509219999998, 0.043080768430999998, 0.10059049936200001, 0.0041465702220000004, 0.026345257945000002, 1.0800000000000001, 3.2400000000000001e-05, 0.0087156000000000022, -2.1600000000000003e-05, 0.005225455324, -2.5146800000000007e-07, -9.6935199999999993e-07, 0.0097427214039999994, 1.6431200000000002e-07, 0.0052243358640000001, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.4690000000000001, -0.10249213, -0.065796510000000002, 0.00083733000000000006, 0.0045028869610000011, -0.0049884025027000008, 4.5320514099999997e-05, 0.0095106031882000001, 3.8484010700000008e-05, 0.012178821593000001, 2.2999999999999998, -0.06598699999999999, 0.10970999999999999, -0.091815999999999981, 0.025835741719999999, 0.0015005498999999995, -0.011866731039999998, 0.02841174175, 0.002177223199999999, 0.01646052403, 1.49, 0.17750369999999999, -0.016479400000000002, -0.30340870000000003, 0.075198175745000012, 0.0023986509219999998, 0.043080768430999998, 0.10059049936200001, -0.0041465702220000004, 0.026345257945000002, 1.0800000000000001, 3.2400000000000001e-05, -0.0087156000000000022, -2.1600000000000003e-05, 0.005225455324, 2.5146800000000007e-07, -9.6935199999999993e-07, 0.0097427214039999994, -1.6431200000000002e-07, 0.0052243358640000001, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0.0001, 0, 0, 0.0001, 0, 0.0001;
	pose_base << 0, 0, 0, 0, 0, 0, 1;
	q << 0, 0, 0, 0, 0, 0, 0, 0;
	tau_j << 0, 0, 0, 0, 0, 0, 0, 0;
	twist_base << 0, 0, 0, 0, 0, 0;
	twist_base_r << 0, 0, 0, 0, 0, 0;
}

// get the parameter: acc_base
Matrix<double,6,1> thunder_tron1::get_acc_base() {return acc_base;}
// get the parameter: acc_base_r
Matrix<double,6,1> thunder_tron1::get_acc_base_r() {return acc_base_r;}
// get the parameter: d3q
Matrix<double,8,1> thunder_tron1::get_d3q() {return d3q;}
// get the parameter: d4q
Matrix<double,8,1> thunder_tron1::get_d4q() {return d4q;}
// get the parameter: ddq
Matrix<double,8,1> thunder_tron1::get_ddq() {return ddq;}
// get the parameter: ddqr
Matrix<double,8,1> thunder_tron1::get_ddqr() {return ddqr;}
// get the parameter: dq
Matrix<double,8,1> thunder_tron1::get_dq() {return dq;}
// get the parameter: dqr
Matrix<double,8,1> thunder_tron1::get_dqr() {return dqr;}
// get the parameter: jerk_base
Matrix<double,6,1> thunder_tron1::get_jerk_base() {return jerk_base;}
// get the parameter: lambda_contact
Matrix<double,6,1> thunder_tron1::get_lambda_contact() {return lambda_contact;}
// get the parameter: par_REG
Matrix<double,120,1> thunder_tron1::get_par_REG() {return par_REG;}
// get the parameter: pose_base
Matrix<double,7,1> thunder_tron1::get_pose_base() {return pose_base;}
// get the parameter: q
Matrix<double,8,1> thunder_tron1::get_q() {return q;}
// get the parameter: tau_j
Matrix<double,8,1> thunder_tron1::get_tau_j() {return tau_j;}
// get the parameter: twist_base
Matrix<double,6,1> thunder_tron1::get_twist_base() {return twist_base;}
// get the parameter: twist_base_r
Matrix<double,6,1> thunder_tron1::get_twist_base_r() {return twist_base_r;}
// set the parameter: acc_base
void thunder_tron1::set_acc_base(Matrix<double,6,1> value) {acc_base = value;}
// set the parameter: acc_base_r
void thunder_tron1::set_acc_base_r(Matrix<double,6,1> value) {acc_base_r = value;}
// set the parameter: d3q
void thunder_tron1::set_d3q(Matrix<double,8,1> value) {d3q = value;}
// set the parameter: d4q
void thunder_tron1::set_d4q(Matrix<double,8,1> value) {d4q = value;}
// set the parameter: ddq
void thunder_tron1::set_ddq(Matrix<double,8,1> value) {ddq = value;}
// set the parameter: ddqr
void thunder_tron1::set_ddqr(Matrix<double,8,1> value) {ddqr = value;}
// set the parameter: dq
void thunder_tron1::set_dq(Matrix<double,8,1> value) {dq = value;}
// set the parameter: dqr
void thunder_tron1::set_dqr(Matrix<double,8,1> value) {dqr = value;}
// set the parameter: jerk_base
void thunder_tron1::set_jerk_base(Matrix<double,6,1> value) {jerk_base = value;}
// set the parameter: lambda_contact
void thunder_tron1::set_lambda_contact(Matrix<double,6,1> value) {lambda_contact = value;}
// set the parameter: par_REG
void thunder_tron1::set_par_REG(Matrix<double,120,1> value) {par_REG = value;}
// set the parameter: pose_base
void thunder_tron1::set_pose_base(Matrix<double,7,1> value) {pose_base = value;}
// set the parameter: q
void thunder_tron1::set_q(Matrix<double,8,1> value) {q = value;}
// set the parameter: tau_j
void thunder_tron1::set_tau_j(Matrix<double,8,1> value) {tau_j = value;}
// set the parameter: twist_base
void thunder_tron1::set_twist_base(Matrix<double,6,1> value) {twist_base = value;}
// set the parameter: twist_base_r
void thunder_tron1::set_twist_base_r(Matrix<double,6,1> value) {twist_base_r = value;}

// Save parameters to file
int thunder_tron1::save_par(string par_file, vector<string> par_list){
	YAML::Node yamlFile;

	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "acc_base"))){
		vector<double> acc_base_vect(acc_base.data(), acc_base.data() + 6);
		yamlFile["acc_base"] = acc_base_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "acc_base_r"))){
		vector<double> acc_base_r_vect(acc_base_r.data(), acc_base_r.data() + 6);
		yamlFile["acc_base_r"] = acc_base_r_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "d3q"))){
		vector<double> d3q_vect(d3q.data(), d3q.data() + 8);
		yamlFile["d3q"] = d3q_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "d4q"))){
		vector<double> d4q_vect(d4q.data(), d4q.data() + 8);
		yamlFile["d4q"] = d4q_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "ddq"))){
		vector<double> ddq_vect(ddq.data(), ddq.data() + 8);
		yamlFile["ddq"] = ddq_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "ddqr"))){
		vector<double> ddqr_vect(ddqr.data(), ddqr.data() + 8);
		yamlFile["ddqr"] = ddqr_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "dq"))){
		vector<double> dq_vect(dq.data(), dq.data() + 8);
		yamlFile["dq"] = dq_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "dqr"))){
		vector<double> dqr_vect(dqr.data(), dqr.data() + 8);
		yamlFile["dqr"] = dqr_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "jerk_base"))){
		vector<double> jerk_base_vect(jerk_base.data(), jerk_base.data() + 6);
		yamlFile["jerk_base"] = jerk_base_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "lambda_contact"))){
		vector<double> lambda_contact_vect(lambda_contact.data(), lambda_contact.data() + 6);
		yamlFile["lambda_contact"] = lambda_contact_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "par_REG"))){
		vector<double> par_REG_vect(par_REG.data(), par_REG.data() + 120);
		yamlFile["par_REG"] = par_REG_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "pose_base"))){
		vector<double> pose_base_vect(pose_base.data(), pose_base.data() + 7);
		yamlFile["pose_base"] = pose_base_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "q"))){
		vector<double> q_vect(q.data(), q.data() + 8);
		yamlFile["q"] = q_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "tau_j"))){
		vector<double> tau_j_vect(tau_j.data(), tau_j.data() + 8);
		yamlFile["tau_j"] = tau_j_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "twist_base"))){
		vector<double> twist_base_vect(twist_base.data(), twist_base.data() + 6);
		yamlFile["twist_base"] = twist_base_vect;
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "twist_base_r"))){
		vector<double> twist_base_r_vect(twist_base_r.data(), twist_base_r.data() + 6);
		yamlFile["twist_base_r"] = twist_base_r_vect;
	}

	try {
		YAML::Emitter emitter;
		emitter.SetIndent(2);
		emitter.SetSeqFormat(YAML::Flow);
		emitter << yamlFile << YAML::Newline;
		std::ofstream fout(par_file);
		fout << emitter.c_str();
		fout.close();
	} catch (const YAML::Exception& e) {
		std::cerr << "Error while generating YAML: " << e.what() << std::endl;
		return 0;
	}
	return 1;
}


// Load parameters from file
int thunder_tron1::load_par(string par_file, vector<string> par_list){
	YAML::Node yamlFile;
	try {
		yamlFile = YAML::LoadFile(par_file);

	} catch (const YAML::Exception& e) {
		std::cerr << "Error while loading parameters: " << e.what() << std::endl;
		return 0;
	}

	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "acc_base"))){
		if (yamlFile["acc_base"]){
			vector<double> vec(yamlFile["acc_base"].as<vector<double>>());
			acc_base = Eigen::Map<Matrix<double,6,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: acc_base not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "acc_base_r"))){
		if (yamlFile["acc_base_r"]){
			vector<double> vec(yamlFile["acc_base_r"].as<vector<double>>());
			acc_base_r = Eigen::Map<Matrix<double,6,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: acc_base_r not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "d3q"))){
		if (yamlFile["d3q"]){
			vector<double> vec(yamlFile["d3q"].as<vector<double>>());
			d3q = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: d3q not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "d4q"))){
		if (yamlFile["d4q"]){
			vector<double> vec(yamlFile["d4q"].as<vector<double>>());
			d4q = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: d4q not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "ddq"))){
		if (yamlFile["ddq"]){
			vector<double> vec(yamlFile["ddq"].as<vector<double>>());
			ddq = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: ddq not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "ddqr"))){
		if (yamlFile["ddqr"]){
			vector<double> vec(yamlFile["ddqr"].as<vector<double>>());
			ddqr = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: ddqr not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "dq"))){
		if (yamlFile["dq"]){
			vector<double> vec(yamlFile["dq"].as<vector<double>>());
			dq = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: dq not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "dqr"))){
		if (yamlFile["dqr"]){
			vector<double> vec(yamlFile["dqr"].as<vector<double>>());
			dqr = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: dqr not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "jerk_base"))){
		if (yamlFile["jerk_base"]){
			vector<double> vec(yamlFile["jerk_base"].as<vector<double>>());
			jerk_base = Eigen::Map<Matrix<double,6,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: jerk_base not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "lambda_contact"))){
		if (yamlFile["lambda_contact"]){
			vector<double> vec(yamlFile["lambda_contact"].as<vector<double>>());
			lambda_contact = Eigen::Map<Matrix<double,6,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: lambda_contact not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "par_REG"))){
		if (yamlFile["par_REG"]){
			vector<double> vec(yamlFile["par_REG"].as<vector<double>>());
			par_REG = Eigen::Map<Matrix<double,120,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: par_REG not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "pose_base"))){
		if (yamlFile["pose_base"]){
			vector<double> vec(yamlFile["pose_base"].as<vector<double>>());
			pose_base = Eigen::Map<Matrix<double,7,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: pose_base not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "q"))){
		if (yamlFile["q"]){
			vector<double> vec(yamlFile["q"].as<vector<double>>());
			q = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: q not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "tau_j"))){
		if (yamlFile["tau_j"]){
			vector<double> vec(yamlFile["tau_j"].as<vector<double>>());
			tau_j = Eigen::Map<Matrix<double,8,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: tau_j not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "twist_base"))){
		if (yamlFile["twist_base"]){
			vector<double> vec(yamlFile["twist_base"].as<vector<double>>());
			twist_base = Eigen::Map<Matrix<double,6,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: twist_base not found!" << std::endl;
			return 0;
		}
	}
	if ((par_list.size()==0)||(std::count(par_list.begin(), par_list.end(), "twist_base_r"))){
		if (yamlFile["twist_base_r"]){
			vector<double> vec(yamlFile["twist_base_r"].as<vector<double>>());
			twist_base_r = Eigen::Map<Matrix<double,6,1>>(vec.data(), vec.size());
		} else {
			std::cerr << "Error while loading parameters: twist_base_r not found!" << std::endl;
			return 0;
		}
	}

	return 1;
}


// Manipulator Coriolis matrix
Eigen::Matrix<double,14,14> thunder_tron1::get_C() {
	thread_local double buffer[196];
	thread_local long long p3[tron1_C_fun_SZ_IW];
	thread_local double p4[tron1_C_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), pose_base.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_C_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,14>>(buffer);
}

// Manipulator Coriolis and centrifugal terms C*dq
Eigen::Matrix<double,14,1> thunder_tron1::get_Cdq() {
	thread_local double buffer[14];
	thread_local long long p3[tron1_Cdq_fun_SZ_IW];
	thread_local double p4[tron1_Cdq_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), pose_base.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_Cdq_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,1>>(buffer);
}

// Manipulator gravity terms
Eigen::Matrix<double,14,1> thunder_tron1::get_G() {
	thread_local double buffer[14];
	thread_local long long p3[tron1_G_fun_SZ_IW];
	thread_local double p4[tron1_G_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_G_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,1>>(buffer);
}

// Jacobian of frame 0
Eigen::Matrix<double,6,14> thunder_tron1::get_J_0() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_0_fun_SZ_IW];
	thread_local double p4[tron1_J_0_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_0_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 1
Eigen::Matrix<double,6,14> thunder_tron1::get_J_1() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_1_fun_SZ_IW];
	thread_local double p4[tron1_J_1_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_1_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 10
Eigen::Matrix<double,6,14> thunder_tron1::get_J_10() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_10_fun_SZ_IW];
	thread_local double p4[tron1_J_10_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_10_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 11
Eigen::Matrix<double,6,14> thunder_tron1::get_J_11() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_11_fun_SZ_IW];
	thread_local double p4[tron1_J_11_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_11_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 2
Eigen::Matrix<double,6,14> thunder_tron1::get_J_2() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_2_fun_SZ_IW];
	thread_local double p4[tron1_J_2_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_2_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 3
Eigen::Matrix<double,6,14> thunder_tron1::get_J_3() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_3_fun_SZ_IW];
	thread_local double p4[tron1_J_3_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_3_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 4
Eigen::Matrix<double,6,14> thunder_tron1::get_J_4() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_4_fun_SZ_IW];
	thread_local double p4[tron1_J_4_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_4_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 5
Eigen::Matrix<double,6,14> thunder_tron1::get_J_5() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_5_fun_SZ_IW];
	thread_local double p4[tron1_J_5_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_5_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 6
Eigen::Matrix<double,6,14> thunder_tron1::get_J_6() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_6_fun_SZ_IW];
	thread_local double p4[tron1_J_6_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_6_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 7
Eigen::Matrix<double,6,14> thunder_tron1::get_J_7() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_7_fun_SZ_IW];
	thread_local double p4[tron1_J_7_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_7_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 8
Eigen::Matrix<double,6,14> thunder_tron1::get_J_8() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_8_fun_SZ_IW];
	thread_local double p4[tron1_J_8_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_8_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of frame 9
Eigen::Matrix<double,6,14> thunder_tron1::get_J_9() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_9_fun_SZ_IW];
	thread_local double p4[tron1_J_9_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_9_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Jacobian of the wheel point at the contact of wheel_L_Link, world axes
Eigen::Matrix<double,3,14> thunder_tron1::get_J_contact_wheel_L_Link() {
	thread_local double buffer[42];
	thread_local long long p3[tron1_J_contact_wheel_L_Link_fun_SZ_IW];
	thread_local double p4[tron1_J_contact_wheel_L_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_contact_wheel_L_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,14>>(buffer);
}

// Time derivative of J_contact_wheel_L_Link
Eigen::Matrix<double,3,14> thunder_tron1::get_J_contact_wheel_L_Link_dot() {
	thread_local double buffer[42];
	thread_local long long p3[tron1_J_contact_wheel_L_Link_dot_fun_SZ_IW];
	thread_local double p4[tron1_J_contact_wheel_L_Link_dot_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data(), dq.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_contact_wheel_L_Link_dot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,14>>(buffer);
}

// Jacobian of the wheel point at the contact of wheel_R_Link, world axes
Eigen::Matrix<double,3,14> thunder_tron1::get_J_contact_wheel_R_Link() {
	thread_local double buffer[42];
	thread_local long long p3[tron1_J_contact_wheel_R_Link_fun_SZ_IW];
	thread_local double p4[tron1_J_contact_wheel_R_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_contact_wheel_R_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,14>>(buffer);
}

// Time derivative of J_contact_wheel_R_Link
Eigen::Matrix<double,3,14> thunder_tron1::get_J_contact_wheel_R_Link_dot() {
	thread_local double buffer[42];
	thread_local long long p3[tron1_J_contact_wheel_R_Link_dot_fun_SZ_IW];
	thread_local double p4[tron1_J_contact_wheel_R_Link_dot_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data(), dq.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_contact_wheel_R_Link_dot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,14>>(buffer);
}

// Jacobian of frame imu_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_imu_Link() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_imu_Link_fun_SZ_IW];
	thread_local double p4[tron1_J_imu_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_imu_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Time second derivative of jacobian matrix of frame imu_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_imu_Link_ddot() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_imu_Link_ddot_fun_SZ_IW];
	thread_local double p4[tron1_J_imu_Link_ddot_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), ddq.data(), pose_base.data(), twist_base.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_imu_Link_ddot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Time derivative of jacobian matrix of frame imu_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_imu_Link_dot() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_imu_Link_dot_fun_SZ_IW];
	thread_local double p4[tron1_J_imu_Link_dot_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), pose_base.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_imu_Link_dot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Pseudo-Inverse of jacobian matrix of frame imu_Link
Eigen::Matrix<double,14,6> thunder_tron1::get_J_imu_Link_pinv() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_imu_Link_pinv_fun_SZ_IW];
	thread_local double p4[tron1_J_imu_Link_pinv_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_imu_Link_pinv_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,6>>(buffer);
}

// Jacobian of frame wheel_L_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_wheel_L_Link() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_L_Link_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_L_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_L_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Time second derivative of jacobian matrix of frame wheel_L_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_wheel_L_Link_ddot() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_L_Link_ddot_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_L_Link_ddot_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), ddq.data(), pose_base.data(), twist_base.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_L_Link_ddot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Time derivative of jacobian matrix of frame wheel_L_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_wheel_L_Link_dot() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_L_Link_dot_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_L_Link_dot_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), pose_base.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_L_Link_dot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Pseudo-Inverse of jacobian matrix of frame wheel_L_Link
Eigen::Matrix<double,14,6> thunder_tron1::get_J_wheel_L_Link_pinv() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_L_Link_pinv_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_L_Link_pinv_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_L_Link_pinv_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,6>>(buffer);
}

// Jacobian of frame wheel_R_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_wheel_R_Link() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_R_Link_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_R_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_R_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Time second derivative of jacobian matrix of frame wheel_R_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_wheel_R_Link_ddot() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_R_Link_ddot_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_R_Link_ddot_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), ddq.data(), pose_base.data(), twist_base.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_R_Link_ddot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Time derivative of jacobian matrix of frame wheel_R_Link
Eigen::Matrix<double,6,14> thunder_tron1::get_J_wheel_R_Link_dot() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_R_Link_dot_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_R_Link_dot_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), pose_base.data(), twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_R_Link_dot_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,14>>(buffer);
}

// Pseudo-Inverse of jacobian matrix of frame wheel_R_Link
Eigen::Matrix<double,14,6> thunder_tron1::get_J_wheel_R_Link_pinv() {
	thread_local double buffer[84];
	thread_local long long p3[tron1_J_wheel_R_Link_pinv_fun_SZ_IW];
	thread_local double p4[tron1_J_wheel_R_Link_pinv_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_J_wheel_R_Link_pinv_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,6>>(buffer);
}

// Manipulator mass matrix
Eigen::Matrix<double,14,14> thunder_tron1::get_M() {
	thread_local double buffer[196];
	thread_local long long p3[tron1_M_fun_SZ_IW];
	thread_local double p4[tron1_M_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_M_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,14>>(buffer);
}

// Contact frame of wheel wheel_L_Link [rolling, lateral, normal], world
Eigen::Matrix<double,3,3> thunder_tron1::get_R_contact_wheel_L_Link() {
	thread_local double buffer[9];
	thread_local long long p3[tron1_R_contact_wheel_L_Link_fun_SZ_IW];
	thread_local double p4[tron1_R_contact_wheel_L_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_R_contact_wheel_L_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,3>>(buffer);
}

// Contact frame of wheel wheel_R_Link [rolling, lateral, normal], world
Eigen::Matrix<double,3,3> thunder_tron1::get_R_contact_wheel_R_Link() {
	thread_local double buffer[9];
	thread_local long long p3[tron1_R_contact_wheel_R_Link_fun_SZ_IW];
	thread_local double p4[tron1_R_contact_wheel_R_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_R_contact_wheel_R_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,3>>(buffer);
}

// Motion subspace of the general prismatic joint P
Eigen::Matrix<double,6,1> thunder_tron1::get_S_JOINT_P(Matrix<double,1,1> q_joint, Matrix<double,3,1> axis) {
	thread_local double buffer[6];
	thread_local long long p3[tron1_S_JOINT_P_fun_SZ_IW];
	thread_local double p4[tron1_S_JOINT_P_fun_SZ_W];
	const double* input_[] = {q_joint.data(), axis.data()};
	double* output_[] = {buffer};
	int check = tron1_S_JOINT_P_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,1>>(buffer);
}

// Motion subspace of the general rotoidal joint R
Eigen::Matrix<double,6,1> thunder_tron1::get_S_JOINT_R(Matrix<double,1,1> q_joint, Matrix<double,3,1> axis) {
	thread_local double buffer[6];
	thread_local long long p3[tron1_S_JOINT_R_fun_SZ_IW];
	thread_local double p4[tron1_S_JOINT_R_fun_SZ_W];
	const double* input_[] = {q_joint.data(), axis.data()};
	double* output_[] = {buffer};
	int check = tron1_S_JOINT_R_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,1>>(buffer);
}

// relative transformation from frame-1to frame 0
Eigen::Matrix<double,4,4> thunder_tron1::get_T_0() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_0_fun_SZ_IW];
	thread_local double p4[tron1_T_0_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_0_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame0to frame 1
Eigen::Matrix<double,4,4> thunder_tron1::get_T_1() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_1_fun_SZ_IW];
	thread_local double p4[tron1_T_1_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_1_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame9to frame 10
Eigen::Matrix<double,4,4> thunder_tron1::get_T_10() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_10_fun_SZ_IW];
	thread_local double p4[tron1_T_10_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_10_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame10to frame 11
Eigen::Matrix<double,4,4> thunder_tron1::get_T_11() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_11_fun_SZ_IW];
	thread_local double p4[tron1_T_11_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_11_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame1to frame 2
Eigen::Matrix<double,4,4> thunder_tron1::get_T_2() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_2_fun_SZ_IW];
	thread_local double p4[tron1_T_2_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_2_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame2to frame 3
Eigen::Matrix<double,4,4> thunder_tron1::get_T_3() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_3_fun_SZ_IW];
	thread_local double p4[tron1_T_3_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_3_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame3to frame 4
Eigen::Matrix<double,4,4> thunder_tron1::get_T_4() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_4_fun_SZ_IW];
	thread_local double p4[tron1_T_4_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_4_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame4to frame 5
Eigen::Matrix<double,4,4> thunder_tron1::get_T_5() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_5_fun_SZ_IW];
	thread_local double p4[tron1_T_5_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_5_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame5to frame 6
Eigen::Matrix<double,4,4> thunder_tron1::get_T_6() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_6_fun_SZ_IW];
	thread_local double p4[tron1_T_6_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_6_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame6to frame 7
Eigen::Matrix<double,4,4> thunder_tron1::get_T_7() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_7_fun_SZ_IW];
	thread_local double p4[tron1_T_7_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_7_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame7to frame 8
Eigen::Matrix<double,4,4> thunder_tron1::get_T_8() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_8_fun_SZ_IW];
	thread_local double p4[tron1_T_8_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_8_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// relative transformation from frame8to frame 9
Eigen::Matrix<double,4,4> thunder_tron1::get_T_9() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_9_fun_SZ_IW];
	thread_local double p4[tron1_T_9_fun_SZ_W];
	const double* input_[] = {q.data()};
	double* output_[] = {buffer};
	int check = tron1_T_9_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// Template transformation of a fixed joint
Eigen::Matrix<double,4,4> thunder_tron1::get_T_JOINT_FIXED(Matrix<double,1,1> q_joint, Matrix<double,3,1> axis) {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_JOINT_FIXED_fun_SZ_IW];
	thread_local double p4[tron1_T_JOINT_FIXED_fun_SZ_W];
	const double* input_[] = {q_joint.data(), axis.data()};
	double* output_[] = {buffer};
	int check = tron1_T_JOINT_FIXED_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// Template transformation of general prismatic joint R
Eigen::Matrix<double,4,4> thunder_tron1::get_T_JOINT_P(Matrix<double,1,1> q_joint, Matrix<double,3,1> axis) {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_JOINT_P_fun_SZ_IW];
	thread_local double p4[tron1_T_JOINT_P_fun_SZ_W];
	const double* input_[] = {q_joint.data(), axis.data()};
	double* output_[] = {buffer};
	int check = tron1_T_JOINT_P_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// Template transformation of general rotoidal joint R
Eigen::Matrix<double,4,4> thunder_tron1::get_T_JOINT_R(Matrix<double,1,1> q_joint, Matrix<double,3,1> axis) {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_JOINT_R_fun_SZ_IW];
	thread_local double p4[tron1_T_JOINT_R_fun_SZ_W];
	const double* input_[] = {q_joint.data(), axis.data()};
	double* output_[] = {buffer};
	int check = tron1_T_JOINT_R_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 0
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_0() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_0_fun_SZ_IW];
	thread_local double p4[tron1_T_w_0_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_0_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 1
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_1() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_1_fun_SZ_IW];
	thread_local double p4[tron1_T_w_1_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_1_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 10
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_10() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_10_fun_SZ_IW];
	thread_local double p4[tron1_T_w_10_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_10_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 11
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_11() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_11_fun_SZ_IW];
	thread_local double p4[tron1_T_w_11_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_11_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 2
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_2() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_2_fun_SZ_IW];
	thread_local double p4[tron1_T_w_2_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_2_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 3
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_3() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_3_fun_SZ_IW];
	thread_local double p4[tron1_T_w_3_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_3_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 4
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_4() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_4_fun_SZ_IW];
	thread_local double p4[tron1_T_w_4_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_4_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 5
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_5() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_5_fun_SZ_IW];
	thread_local double p4[tron1_T_w_5_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_5_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 6
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_6() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_6_fun_SZ_IW];
	thread_local double p4[tron1_T_w_6_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_6_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 7
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_7() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_7_fun_SZ_IW];
	thread_local double p4[tron1_T_w_7_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_7_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 8
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_8() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_8_fun_SZ_IW];
	thread_local double p4[tron1_T_w_8_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_8_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame 9
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_9() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_9_fun_SZ_IW];
	thread_local double p4[tron1_T_w_9_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_9_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame imu_Link
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_imu_Link() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_imu_Link_fun_SZ_IW];
	thread_local double p4[tron1_T_w_imu_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_imu_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame wheel_L_Link
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_wheel_L_Link() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_wheel_L_Link_fun_SZ_IW];
	thread_local double p4[tron1_T_w_wheel_L_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_wheel_L_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// absolute transformation from frame world to frame wheel_R_Link
Eigen::Matrix<double,4,4> thunder_tron1::get_T_w_wheel_R_Link() {
	thread_local double buffer[16];
	thread_local long long p3[tron1_T_w_wheel_R_Link_fun_SZ_IW];
	thread_local double p4[tron1_T_w_wheel_R_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_T_w_wheel_R_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,4,4>>(buffer);
}

// Conversion from dynamic to regressor parameters
Eigen::Matrix<double,120,1> thunder_tron1::get_dyn2reg() {
	thread_local double buffer[120];
	thread_local long long p3[tron1_dyn2reg_fun_SZ_IW];
	thread_local double p4[tron1_dyn2reg_fun_SZ_W];
	const double** input_ = nullptr;
	double* output_[] = {buffer};
	int check = tron1_dyn2reg_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,120,1>>(buffer);
}

// Linearisation: d(dx/dt)/dx of the tangent coordinates
Eigen::Matrix<double,14,14> thunder_tron1::get_lin_Ak() {
	thread_local double buffer[196];
	thread_local long long p3[tron1_lin_Ak_fun_SZ_IW];
	thread_local double p4[tron1_lin_Ak_fun_SZ_W];
	const double* input_[] = {twist_base.data()};
	double* output_[] = {buffer};
	int check = tron1_lin_Ak_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,14>>(buffer);
}

// Linearisation: d residual / d(du, lambda) = [M, -Jc^T; Jc, 0]
Eigen::Matrix<double,20,20> thunder_tron1::get_lin_E() {
	thread_local double buffer[400];
	thread_local long long p3[tron1_lin_E_fun_SZ_IW];
	thread_local double p4[tron1_lin_E_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data(), dq.data(), twist_base.data(), ddq.data(), tau_j.data(), lambda_contact.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_lin_E_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,20,20>>(buffer);
}

// Linearisation: d residual / dtau_j
Eigen::Matrix<double,20,8> thunder_tron1::get_lin_Ftau() {
	thread_local double buffer[160];
	thread_local long long p3[tron1_lin_Ftau_fun_SZ_IW];
	thread_local double p4[tron1_lin_Ftau_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data(), dq.data(), twist_base.data(), ddq.data(), tau_j.data(), lambda_contact.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_lin_Ftau_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,20,8>>(buffer);
}

// Linearisation: d residual / du
Eigen::Matrix<double,20,14> thunder_tron1::get_lin_Fu() {
	thread_local double buffer[280];
	thread_local long long p3[tron1_lin_Fu_fun_SZ_IW];
	thread_local double p4[tron1_lin_Fu_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data(), dq.data(), twist_base.data(), ddq.data(), tau_j.data(), lambda_contact.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_lin_Fu_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,20,14>>(buffer);
}

// Linearisation: d residual / dx (tangent configuration) (contacts: 2)
Eigen::Matrix<double,20,14> thunder_tron1::get_lin_Fx() {
	thread_local double buffer[280];
	thread_local long long p3[tron1_lin_Fx_fun_SZ_IW];
	thread_local double p4[tron1_lin_Fx_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data(), dq.data(), twist_base.data(), ddq.data(), tau_j.data(), lambda_contact.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_lin_Fx_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,20,14>>(buffer);
}

// Contact point of wheel wheel_L_Link on the ground, world
Eigen::Matrix<double,3,1> thunder_tron1::get_p_contact_wheel_L_Link() {
	thread_local double buffer[3];
	thread_local long long p3[tron1_p_contact_wheel_L_Link_fun_SZ_IW];
	thread_local double p4[tron1_p_contact_wheel_L_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_p_contact_wheel_L_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,1>>(buffer);
}

// Contact point of wheel wheel_R_Link on the ground, world
Eigen::Matrix<double,3,1> thunder_tron1::get_p_contact_wheel_R_Link() {
	thread_local double buffer[3];
	thread_local long long p3[tron1_p_contact_wheel_R_Link_fun_SZ_IW];
	thread_local double p4[tron1_p_contact_wheel_R_Link_fun_SZ_W];
	const double* input_[] = {q.data(), pose_base.data()};
	double* output_[] = {buffer};
	int check = tron1_p_contact_wheel_R_Link_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,3,1>>(buffer);
}

// Kinematic parameters
Eigen::Matrix<double,72,1> thunder_tron1::get_par_KIN() {
	thread_local double buffer[72];
	thread_local long long p3[tron1_par_KIN_fun_SZ_IW];
	thread_local double p4[tron1_par_KIN_fun_SZ_W];
	const double** input_ = nullptr;
	double* output_[] = {buffer};
	int check = tron1_par_KIN_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,72,1>>(buffer);
}

// Last link to end-effector frame.
Eigen::Matrix<double,6,1> thunder_tron1::get_par_Ln2EE() {
	thread_local double buffer[6];
	thread_local long long p3[tron1_par_Ln2EE_fun_SZ_IW];
	thread_local double p4[tron1_par_Ln2EE_fun_SZ_W];
	const double** input_ = nullptr;
	double* output_[] = {buffer};
	int check = tron1_par_Ln2EE_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,1>>(buffer);
}

// World to base frame.
Eigen::Matrix<double,6,1> thunder_tron1::get_par_world2L0() {
	thread_local double buffer[6];
	thread_local long long p3[tron1_par_world2L0_fun_SZ_IW];
	thread_local double p4[tron1_par_world2L0_fun_SZ_W];
	const double** input_ = nullptr;
	double* output_[] = {buffer};
	int check = tron1_par_world2L0_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,6,1>>(buffer);
}

// Conversion from regressor to dynamic parameters
Eigen::Matrix<double,120,1> thunder_tron1::get_reg2dyn() {
	thread_local double buffer[120];
	thread_local long long p3[tron1_reg2dyn_fun_SZ_IW];
	thread_local double p4[tron1_reg2dyn_fun_SZ_W];
	const double* input_[] = {par_REG.data()};
	double* output_[] = {buffer};
	int check = tron1_reg2dyn_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,120,1>>(buffer);
}

// Joint torques M*ddq + C*dq + G (RNEA)
Eigen::Matrix<double,14,1> thunder_tron1::get_tau() {
	thread_local double buffer[14];
	thread_local long long p3[tron1_tau_fun_SZ_IW];
	thread_local double p4[tron1_tau_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), ddq.data(), pose_base.data(), twist_base.data(), acc_base.data()};
	double* output_[] = {buffer};
	int check = tron1_tau_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,1>>(buffer);
}

// Reference joint torques M*ddqr + C*dqr + G (modified RNEA)
Eigen::Matrix<double,14,1> thunder_tron1::get_tau_r() {
	thread_local double buffer[14];
	thread_local long long p3[tron1_tau_r_fun_SZ_IW];
	thread_local double p4[tron1_tau_r_fun_SZ_W];
	const double* input_[] = {q.data(), dq.data(), dqr.data(), ddqr.data(), pose_base.data(), twist_base.data(), twist_base_r.data(), acc_base_r.data()};
	double* output_[] = {buffer};
	int check = tron1_tau_r_fun(input_, output_, p3, p4, 0);
	return Eigen::Map<Eigen::Matrix<double,14,1>>(buffer);
}

