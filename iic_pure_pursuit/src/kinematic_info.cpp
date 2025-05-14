#include "iic_pure_pursuit/kinematic_info.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{
  KinematicInformation::KinematicInformation(){
    this->necessary_states = {"x", "y", "heading_angle", "linear_velocity", "angular_velocity"};
    this->necessary_inputs = {"linear_acceleration", "angular_acceleration"};
  }

  KinematicInformation::KinematicInformation(
    rclcpp::Logger & logger, const std::string & kinematic_type, const bool use_rk4
  ){
    this->necessary_states = {"x", "y", "heading_angle", "linear_velocity", "angular_velocity"};
    this->necessary_inputs = {"linear_acceleration", "angular_acceleration"};
    this->logger = &logger;
    std::filesystem::path iic_pure_pursuit_share = std::filesystem::path(ament_index_cpp::get_package_share_directory("iic_pure_pursuit"));
    std::filesystem::path python_script_dir = std::filesystem::path("python_casadi");
    std::filesystem::path discrete_model_path     = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("time_discrete_model.casadi");
    std::filesystem::path kinematic_info_path     = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("kinematic_information.json");
    std::filesystem::path python_script_kinematic = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("kinematic.py");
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
      RCLCPP_INFO(*(this->logger), "Succesfully loaded kinematic information from JSON file %s", kinematic_info_path.c_str());
    }catch (const std::exception &e) {
      RCLCPP_FATAL(*(this->logger), "Error loading kinematic information from JSON file %s: %s", kinematic_info_path.c_str(), e.what());
    }
  }

  void KinematicInformation::load_time_discrete_model(const std::string & discrete_model_path){
    try{
      this->time_discrete_model = iic::load_casadi_function(discrete_model_path);
      RCLCPP_INFO(*(this->logger), "Successfully loaded time discrete model from file %s", discrete_model_path.c_str());
    }catch (const std::exception & e) {
      RCLCPP_FATAL(*(this->logger), "Failed to load time discrete model from file %s", discrete_model_path.c_str());
    }
  }

  void KinematicInformation::print() const{
    std::cout << "Kinematic Model Information:\n";
    std::cout << "Name: " << name << "\n";
    std::cout << "Description: " << description << "\n";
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
      std::string des = "";
      if(parameter_description.find(key) != parameter_description.end()){
        des = parameter_description.at(key);
      }
      std::cout << "Parameter[" << value << "]: " << key << " (default: " << parameter_defaults.at(key) << ") Description: " << des << "\n";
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
        RCLCPP_FATAL(*(this->logger), "Kinematic information needs to define the state index of '%s'", state_key.c_str());
      }
    }
    for(const std::string &input_key : this->necessary_inputs){
      if(this->input_index.find(input_key) == this->input_index.end()){
        RCLCPP_FATAL(*(this->logger), "Kinematic information needs to define the input index of '%s'", input_key.c_str());
      }
    }
  }

} // namespace iic


