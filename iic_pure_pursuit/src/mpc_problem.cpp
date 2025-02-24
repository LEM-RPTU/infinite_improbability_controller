#include "iic_pure_pursuit/mpc_problem.hpp"

namespace mpc_problem{
    KinematicInformation::KinematicInformation(){
        this->necessary_states = {"x", "y", "heading_angle", "linear_velocity", "angular_velocity"};
        this->necessary_inputs = {"linear_acceleration", "angular_acceleration"};
    }

    void KinematicInformation::load_from_config(const std::string &filename){
        std::ifstream ifs(filename);
        nlohmann::json json_file = nlohmann::json::parse(ifs);
        std::cout << json_file.dump() << std::endl;
        this->name = json_file["name"].get<std::string>();
        this->sample_time = json_file["sample_time"].get<float>();
        this->state_dimension = json_file["state_dimension"].get<int>();
        this->input_dimension = json_file["input_dimension"].get<int>();
        this->parameter_dimension = json_file["parameter_dimension"].get<int>();
        for (auto& [key, value] : json_file["state_index"].items()) {
            this->state_index[key] = value.get<int>();
        }
        for (auto& [key, value] : json_file["input_index"].items()) {
            this->input_index[key] = value.get<int>();
        }
        for (auto& [key, value] : json_file["parameter_index"].items()) {
            this->parameter_index[key] = value.get<int>();
        }
    }
    
    void KinematicInformation::print() const{
        std::cout << "Kinematic Model Information:\n";
        std::cout << "Name: " << name << "\n";
        std::cout << "Sample Time: " << sample_time << "\n";
        std::cout << "State Dimension: " << state_dimension << "\n";
        std::cout << "Input Dimension: " << input_dimension << "\n";
        std::cout << "States:\n";
        for (const auto& [key, value] : state_index) {
            std::cout << "State Index[" << value << "]: " << key << "\n";
        }
        std::cout << "Inputs:\n";
        for (const auto& [key, value] : input_index) {
            std::cout << "Input Index[" << value << "]: " << key << "\n";
        }
        std::cout << "Parameters:\n";
        for (const auto& [key, value] : parameter_index) {
            std::cout << "Parameter Index[" << value << "]: " << key << "\n";
        }  
    }
    
    void KinematicInformation::parse_index(const std::string &value, std::map<std::string, int> &index){
        std::istringstream iss(value);
        std::string pair;
        while (std::getline(iss, pair, ',')) {
            std::istringstream pair_ss(pair);
            std::string key;
            int val;
            std::getline(pair_ss, key, '=');
            pair_ss >> val;
            key.erase(std::remove(key.begin(), key.end(), ' '), key.end());
            index[key] = val;
        }
    }

    void KinematicInformation::check_for_necessary_entries(rclcpp::Logger &logger) const{
        // bool state_missing = false;
        for(const std::string &state_key : this->necessary_states){
            if(this->state_index.find(state_key) == this->state_index.end()){
                // state_missing = true;
                RCLCPP_FATAL(logger, "Kinematic information needs to define the state index of '%s'", state_key.c_str());
            }
        }
        // bool input_missing = false;
        for(const std::string &input_key : this->necessary_inputs){
            if(this->input_index.find(input_key) == this->input_index.end()){
                // input_missing = true;
                RCLCPP_FATAL(logger, "Kinematic information needs to define the input index of '%s'", input_key.c_str());
            }
        }
    }

bool create_mpc_problem(MPCParameters mpc_params, std::string python_script_path){
    std::string python_args = "";
    if(mpc_params.use_rk4){
        python_args += " --use_rk4";
    }
    else{
        // default is euler-method
    } 
    if(mpc_params.use_max_cpu_time){
        //see https://coin-or.github.io/Ipopt/OPTIONS.html max_cpu_time
        python_args += " --use_max_cpu_time";
    }else{
        // 
    }
    python_args += " --mpc_cycle_time " + num_2_str(mpc_params.mpc_cycle_time);
    python_args += " --length_prediction_horizon " + num_2_str(mpc_params.length_prediction_horizon);
    python_args += " --state_const_tolerance " + num_2_str(mpc_params.state_const_tolerance);
    python_args += " --max_linear_velocity " + num_2_str(mpc_params.max_linear_velocity);
    python_args += " --max_angular_velocity " + num_2_str(mpc_params.max_angular_velocity);
    python_args += " --max_linear_acceleration " + num_2_str(mpc_params.max_linear_acceleration);
    python_args += " --max_angular_acceleration " + num_2_str(mpc_params.max_angular_acceleration);
    python_args += " --w_pos " + num_2_str(mpc_params.w_pos);
    python_args += " --w_heading " + num_2_str(mpc_params.w_heading);
    python_args += " --w_lin_vel " + num_2_str(mpc_params.w_lin_vel);
    python_args += " --w_lin_acc " + num_2_str(mpc_params.w_lin_acc);
    python_args += " --w_ang_acc " + num_2_str(mpc_params.w_ang_acc);
    python_args += " --w_radius " + num_2_str(mpc_params.w_radius);
    python_args += " --w_avoid_getting_stuck " + num_2_str(mpc_params.w_avoid_getting_stuck);
    python_args += " --w_slag_static_obstacles " + num_2_str(mpc_params.w_slag_static_obstacles);
    python_args += " --mpc_file_name " + mpc_params.mpc_file_name;
    python_args += " --kinematic_file_name " + mpc_params.kinematic_file_name;
    python_args += " --max_number_obstacles " + num_2_str(mpc_params.max_number_obstacles);
    python_args += " --max_number_verteces_per_obstacles " + num_2_str(mpc_params.max_number_verteces_per_obstacles);
    python_args += " --sigmoid_scaling_const " + num_2_str(mpc_params.sigmoid_scaling_const);
    std::string python_file_with_arguments = python_script_path+python_args;
    int returnCode = system(("python3 "+python_file_with_arguments).c_str());
    if (returnCode != 0){
        return false;
    }else{
        return true;
    }
}
casadi::Function load_casadi_function(std::string casadi_file_path){
    casadi::SX a = casadi::SX::sym("a");
    casadi::Function loadFunc("loadFunc", {a}, {10*a}); //an arbitrary function just to load another function
    return loadFunc.load(casadi_file_path);
}
std::string num_2_str(double num){
    std::ostringstream oss;
    oss << num;
    return oss.str();
}
MPCParameters::MPCParameters(rclcpp_lifecycle::LifecycleNode::WeakPtr node_weak_ptr, std::string plugin_name){
    this->node = node_weak_ptr;
    this->plugin_name = plugin_name;
}
MPCParameters::MPCParameters(){}
void MPCParameters::declare_parameters(){
  auto node_shared_ptr = this->node.lock();
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, "controller_frequency", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".transform_tolerance", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".length_prediction_horizon", rclcpp::ParameterValue(15));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".use_rk4", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".use_max_cpu_time", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".compensate_computation_time", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".expected_computation_time", rclcpp::ParameterValue(50e-3));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".mpc_file_name", rclcpp::ParameterValue("mpc_problem"));   
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".kinematic_file_name", rclcpp::ParameterValue("kinematic"));   
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".state_const_tolerance", rclcpp::ParameterValue(1.0e-9));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".desired_velocity", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_linear_velocity", rclcpp::ParameterValue(0.7));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_angular_velocity", rclcpp::ParameterValue(0.3));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_linear_acceleration", rclcpp::ParameterValue(0.7));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_angular_acceleration", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_pos", rclcpp::ParameterValue(100.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_heading", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_lin_vel", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_lin_acc", rclcpp::ParameterValue(1.0e+4));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_ang_acc", rclcpp::ParameterValue(500.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_radius", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_avoid_getting_stuck", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_slag_static_obstacles", rclcpp::ParameterValue(1.0e6));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_k_at_waypoints", rclcpp::ParameterValue(300.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_number_obstacles", rclcpp::ParameterValue(8));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_number_verteces_per_obstacles", rclcpp::ParameterValue(8));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".sigmoid_scaling_const", rclcpp::ParameterValue(7.0));
}
void MPCParameters::load_parameters(){
  auto node_shared_ptr = this->node.lock();
  this->mpc_cycle_time = 1.0 / node_shared_ptr->get_parameter("controller_frequency").as_double();
  this->transform_tolerance = node_shared_ptr->get_parameter(this->plugin_name + ".transform_tolerance").as_double();
  this->length_prediction_horizon = node_shared_ptr->get_parameter(this->plugin_name + ".length_prediction_horizon").as_int();
  this->use_rk4 = node_shared_ptr->get_parameter(this->plugin_name + ".use_rk4").as_bool();
  this->use_max_cpu_time = node_shared_ptr->get_parameter(this->plugin_name + ".use_max_cpu_time").as_bool();
  this->compensate_computation_time = node_shared_ptr->get_parameter(this->plugin_name + ".compensate_computation_time").as_bool();
  this->expected_computation_time = node_shared_ptr->get_parameter(this->plugin_name + ".expected_computation_time").as_double();
  this->mpc_file_name = node_shared_ptr->get_parameter(this->plugin_name + ".mpc_file_name").as_string();
  this->kinematic_file_name = node_shared_ptr->get_parameter(this->plugin_name + ".kinematic_file_name").as_string();
  this->state_const_tolerance = node_shared_ptr->get_parameter(this->plugin_name + ".state_const_tolerance").as_double();
  this->desired_velocity = node_shared_ptr->get_parameter(this->plugin_name + ".desired_velocity").as_double();
  this->max_linear_velocity = node_shared_ptr->get_parameter(this->plugin_name + ".max_linear_velocity").as_double();
  this->max_angular_velocity = node_shared_ptr->get_parameter(this->plugin_name + ".max_angular_velocity").as_double();
  this->max_linear_acceleration = node_shared_ptr->get_parameter(this->plugin_name + ".max_linear_acceleration").as_double();
  this->max_angular_acceleration = node_shared_ptr->get_parameter(this->plugin_name + ".max_angular_acceleration").as_double();
  this->w_pos = node_shared_ptr->get_parameter(this->plugin_name + ".w_pos").as_double();
  this->w_heading = node_shared_ptr->get_parameter(this->plugin_name + ".w_heading").as_double();
  this->w_lin_vel = node_shared_ptr->get_parameter(this->plugin_name + ".w_lin_vel").as_double();
  this->w_lin_acc = node_shared_ptr->get_parameter(this->plugin_name + ".w_lin_acc").as_double();
  this->w_ang_acc = node_shared_ptr->get_parameter(this->plugin_name + ".w_ang_acc").as_double();
  this->w_radius = node_shared_ptr->get_parameter(this->plugin_name + ".w_radius").as_double();
  this->w_avoid_getting_stuck = node_shared_ptr->get_parameter(this->plugin_name + ".w_avoid_getting_stuck").as_double();
  this->w_slag_static_obstacles = node_shared_ptr->get_parameter(this->plugin_name + ".w_slag_static_obstacles").as_double();
  this->w_k_at_waypoints = node_shared_ptr->get_parameter(this->plugin_name + ".w_k_at_waypoints").as_double();
  this->max_number_obstacles = node_shared_ptr->get_parameter(this->plugin_name + ".max_number_obstacles").as_int();
  this->max_number_verteces_per_obstacles = node_shared_ptr->get_parameter(this->plugin_name + ".max_number_verteces_per_obstacles").as_int();
  this->sigmoid_scaling_const = node_shared_ptr->get_parameter(this->plugin_name + ".sigmoid_scaling_const").as_double();
}
} // namespace mpc_problem


