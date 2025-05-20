#include "iic_pure_pursuit/kinematic_info.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{
  KinematicInformation::KinematicInformation(){
    this->necessary_states = {"x", "y", "heading_angle"};
    this->necessary_inputs = {};
  }

  KinematicInformation::KinematicInformation(
    rclcpp::Logger & logger, const std::string & kinematic_type, const bool use_rk4
  ){
    this->necessary_states = {"x", "y", "heading_angle", "linear_velocity", "angular_velocity"};
    this->necessary_inputs = {"linear_acceleration", "angular_acceleration"};
    this->logger = &logger;
    std::filesystem::path iic_pure_pursuit_share = std::filesystem::path(ament_index_cpp::get_package_share_directory("iic_pure_pursuit"));
    std::filesystem::path python_script_dir = std::filesystem::path("python_casadi");
    std::filesystem::path kinematics_dir = std::filesystem::path("kinematics");
    std::filesystem::path discrete_model_path     = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("time_discrete_model.casadi");
    std::filesystem::path kinematic_info_path     = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("kinematic_information.json");
    std::filesystem::path python_script_kinematic = iic_pure_pursuit_share / python_script_dir / kinematics_dir / std::filesystem::path("kinematic.py");
    call_python_to_export_infos_into_json(python_script_kinematic.string(), kinematic_type);
    call_python_to_export_discrete_model(python_script_kinematic.string(), kinematic_type, use_rk4);
    load_infos_from_json_file(kinematic_info_path.string());
    load_time_discrete_model(discrete_model_path.string());
    check_for_necessary_entries();
  }

  void KinematicInformation::call_python_to_export_infos_into_json(const std::string& python_script_kinematic, const std::string & kinematic_type){
    std::string python_args = " --kinematic_type " + kinematic_type;
    int returnCode = system(("python3 " + python_script_kinematic + " export_kinematic_information " + python_args).c_str());
    if (returnCode == 0){
      RCLCPP_INFO(*(this->logger), "Successfully called script %s to export kinematic information into a json file.", python_script_kinematic.c_str());
    }else{
      RCLCPP_FATAL(*(this->logger), "Error while called script %s to export kinematic information into a json file.", python_script_kinematic.c_str());
      std::string error_message("Error while called script ");
      error_message.append(python_script_kinematic);
      error_message.append(" to export kinematic information into a json file.");
      throw std::runtime_error(error_message);
    }
  }

  void KinematicInformation::call_python_to_export_discrete_model(const std::string& python_script_kinematic, const std::string & kinematic_type, const bool use_rk4){
    std::string python_args = " --kinematic_type " + kinematic_type;
    if(use_rk4){
      python_args += " --use_rk4 ";
    }
    int returnCode = system(("python3 " + python_script_kinematic + " export_time_discrete_model " + python_args).c_str());
    if (returnCode == 0){
      RCLCPP_INFO(*(this->logger), "Successfully called script %s to export time discrete state space model.", python_script_kinematic.c_str());
    }else{
      RCLCPP_FATAL(*(this->logger), "Error while called script %s to export time discrete state space model.", python_script_kinematic.c_str());
      std::string error_message("Error while called script ");
      error_message.append(python_script_kinematic);
      error_message.append(" to export time discrete state space model.");
      throw std::runtime_error(error_message);
    }
  }

  void KinematicInformation::load_infos_from_json_file(const std::string &kinematic_info_path){
    try{
      std::ifstream ifs(kinematic_info_path);
      nlohmann::json json_file = nlohmann::json::parse(ifs);
      std::cout << json_file.dump() << std::endl;
      this->name = json_file["name"].get<std::string>();
      this->description = json_file["description"].get<std::string>();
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
      for (auto& [key, value] : json_file["parameter_defaults"].items()) {
        this->parameter_defaults[key] = value.get<double>();
      }
      for (auto& [key, value] : json_file["parameter_description"].items()) {
        this->parameter_description[key] = value.get<std::string>();
      }
      this->default_mpc_components.clear();
      for (const auto & default_mpc_component : json_file["default_mpc_components"]){
        this->default_mpc_components.push_back(default_mpc_component.get<std::string>());
      }
      RCLCPP_INFO(*(this->logger), "Successfully loaded kinematic information from JSON file %s", kinematic_info_path.c_str());
    }catch (const std::exception &e) {
      RCLCPP_FATAL(*(this->logger), "Error loading kinematic information from JSON file %s. Original exception %s", kinematic_info_path.c_str(), e.what());
      std::string error_message("Error loading kinematic information from JSON file ");
      error_message.append(kinematic_info_path);
      error_message.append(". Original Exception: ");
      error_message.append(e.what());
      throw std::runtime_error(error_message);
    }
  }

  void KinematicInformation::load_time_discrete_model(const std::string & discrete_model_path){
    try{
      this->time_discrete_model = iic::load_casadi_function(discrete_model_path);
      RCLCPP_INFO(*(this->logger), "Successfully loaded time discrete model from file %s", discrete_model_path.c_str());
    }catch (const std::exception & e) {
      RCLCPP_FATAL(*(this->logger), "Error: Failed to load time discrete model from file %s. Original exception: %s", discrete_model_path.c_str(), e.what());
      std::string error_message("Error: Failed to load time discrete model from file ");
      error_message.append(discrete_model_path);
      error_message.append(". Original Exception: ");
      error_message.append(e.what());
      throw std::runtime_error(error_message);
    }
  }

  void KinematicInformation::print() const{
    std::cout << "Kinematic Model Information:\n";
    std::cout << "Name: " << name << "\n";
    std::cout << "Description: " << description << "\n";
    std::cout << "State Dimension: " << state_dimension << "\n";
    std::cout << "Input Dimension: " << input_dimension << "\n";
    std::cout << "States:\n";
    for (const auto& [state_name, state_i] : state_index) {
      std::cout << "State[" << state_i << "]: " << state_name << "\n";
    }
    std::cout << "Inputs:\n";
    for (const auto& [input_name, input_i] : input_index) {
      std::cout << "Input[" << input_i << "]: " << input_name << "\n";
    }
    std::cout << "Parameters:\n";
    for (const auto& [param_name, value] : parameter_index) {
      std::string des = "";
      if(this->parameter_description.find(param_name) != this->parameter_description.end()){
        des = this->parameter_description.at(param_name);
      }
      std::string param_value = "not_defined_yet";
      if(this->kinematic_params_values.find(param_name) != this->kinematic_params_values.end()){
        param_value = iic::num_2_str(this->kinematic_params_values.at(param_name));
      }
      std::cout << "Parameter[" << value << "]: " << param_name << " = " << param_value << " (default: " << parameter_defaults.at(param_name) << ") Description: " << des << "\n";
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

  void KinematicInformation::check_for_necessary_entries() const{
    for(const std::string &state_key : this->necessary_states){
      if(this->state_index.find(state_key) == this->state_index.end()){
        RCLCPP_FATAL(*(this->logger), "Error: Kinematic information needs to define the state index of '%s'", state_key.c_str());
        std::string error_message("Error: Kinematic information needs to define the state index of '");
        error_message.append(state_key);
        error_message.append("'");
        throw std::runtime_error(error_message);
      }
    }
    for(const std::string &input_key : this->necessary_inputs){
      if(this->input_index.find(input_key) == this->input_index.end()){
        RCLCPP_FATAL(*(this->logger), "Error: Kinematic information needs to define the input index of '%s'", input_key.c_str());
        std::string error_message("Error: Kinematic information needs to define the input index of '");
        error_message.append(input_key);
        error_message.append("'");
        throw std::runtime_error(error_message);
      }
    }
  }

  void KinematicInformation::save_values_of_kinematic_params(const std::map<std::string, double> & kinematic_params){
    this->kinematic_params_values = kinematic_params;
    this->kinematic_params_values_as_casadi_dm = casadi::DM::zeros(this->parameter_dimension);
    for(const auto & [param_name, param_value] : kinematic_params){
      if(this->parameter_index.find(param_name) != this->parameter_index.end()){
        int param_index = this->parameter_index.at(param_name);
        this->kinematic_params_values_as_casadi_dm(param_index) = param_value;
      }else{
        RCLCPP_FATAL(*(this->logger), "Error: Kinematic information does not define the parameter '%s'", param_name.c_str());
        std::string error_message("Error: Kinematic information does not define the parameter '");
        error_message.append(param_name);
        error_message.append("'");
        throw std::runtime_error(error_message);
      }
    }
  }

} // namespace iic


