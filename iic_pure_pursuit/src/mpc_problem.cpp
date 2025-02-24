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
            std::cout << "State[" << value << "]: " << key << "\n";
        }
        std::cout << "Inputs:\n";
        for (const auto& [key, value] : input_index) {
            std::cout << "Input[" << value << "]: " << key << "\n";
        }
        std::cout << "Parameters:\n";
        for (const auto& [key, value] : parameter_index) {
            std::cout << "Parameter[" << value << "]: " << key << "\n";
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

bool create_mpc_problem(iic_pure_pursuit::ParameterHandler mpc_params, std::string python_script_path){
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
} // namespace mpc_problem


