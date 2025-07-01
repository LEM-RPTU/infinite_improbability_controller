#include "iic_pure_pursuit/parameter_handler.hpp"

namespace iic_pure_pursuit{

ParameterHandler::ParameterHandler(){}

ParameterHandler::ParameterHandler(rclcpp_lifecycle::LifecycleNode::WeakPtr node_weak_ptr, std::string plugin_name, rclcpp::Logger & logger){
    this->node = node_weak_ptr;
    this->plugin_name = plugin_name;
    this->logger = &logger;
}

void ParameterHandler::declare_parameters(){
  auto node_shared_ptr = this->node.lock();
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, "controller_frequency", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".transform_tolerance", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".length_prediction_horizon", rclcpp::ParameterValue(15));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".use_rk4", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".use_max_cpu_time", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".compensate_computation_time", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".expected_computation_time", rclcpp::ParameterValue(50e-3));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".state_const_tolerance", rclcpp::ParameterValue(1.0e-9));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".desired_velocity", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_slag_static_obstacles", rclcpp::ParameterValue(1.0e3));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".w_k_at_waypoints", rclcpp::ParameterValue(300.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_number_obstacles", rclcpp::ParameterValue(4));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".max_number_verteces_per_obstacles", rclcpp::ParameterValue(8));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".sigmoid_scaling_const", rclcpp::ParameterValue(7.0));
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".kinematic_type", rclcpp::ParameterValue("differential"));   
}

void ParameterHandler::load_parameters(){
  auto node_shared_ptr = this->node.lock();
  this->mpc_cycle_time = 1.0 / node_shared_ptr->get_parameter("controller_frequency").as_double();
  this->transform_tolerance = node_shared_ptr->get_parameter(this->plugin_name + ".transform_tolerance").as_double();
  this->length_prediction_horizon = node_shared_ptr->get_parameter(this->plugin_name + ".length_prediction_horizon").as_int();
  this->use_rk4 = node_shared_ptr->get_parameter(this->plugin_name + ".use_rk4").as_bool();
  this->use_max_cpu_time = node_shared_ptr->get_parameter(this->plugin_name + ".use_max_cpu_time").as_bool();
  this->compensate_computation_time = node_shared_ptr->get_parameter(this->plugin_name + ".compensate_computation_time").as_bool();
  this->expected_computation_time = node_shared_ptr->get_parameter(this->plugin_name + ".expected_computation_time").as_double();
  this->state_const_tolerance = node_shared_ptr->get_parameter(this->plugin_name + ".state_const_tolerance").as_double();
  this->desired_velocity = node_shared_ptr->get_parameter(this->plugin_name + ".desired_velocity").as_double();
  this->w_slag_static_obstacles = node_shared_ptr->get_parameter(this->plugin_name + ".w_slag_static_obstacles").as_double();
  this->w_k_at_waypoints = node_shared_ptr->get_parameter(this->plugin_name + ".w_k_at_waypoints").as_double();
  this->max_number_obstacles = node_shared_ptr->get_parameter(this->plugin_name + ".max_number_obstacles").as_int();
  this->max_number_verteces_per_obstacles = node_shared_ptr->get_parameter(this->plugin_name + ".max_number_verteces_per_obstacles").as_int();
  this->sigmoid_scaling_const = node_shared_ptr->get_parameter(this->plugin_name + ".sigmoid_scaling_const").as_double();
  this->kinematic_type = node_shared_ptr->get_parameter(this->plugin_name + ".kinematic_type").as_string();
}


void ParameterHandler::declare_kinematic_params(const iic::KinematicInformation & kinematic_info){
  auto node_shared_ptr = this->node.lock();
  for(const auto & [param_name, param_default] : kinematic_info.parameter_defaults){
    bool description_exists_for_this_param = kinematic_info.parameter_description.find(param_name) != kinematic_info.parameter_description.end();
    if(description_exists_for_this_param){
      rcl_interfaces::msg::ParameterDescriptor description = rcl_interfaces::msg::ParameterDescriptor{};
      description.description = kinematic_info.parameter_description.at(param_name);
      nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".kinematic_params." + param_name, rclcpp::ParameterValue(param_default), description);
    }else{
      nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".kinematic_params." + param_name, rclcpp::ParameterValue(param_default));
    }
  }
}

void ParameterHandler::load_kinematic_params(const iic::KinematicInformation &kinematic_info){
  auto node_shared_ptr = this->node.lock();
  for(const auto & [param_name, _] : kinematic_info.parameter_index){
    this->kinematic_params[param_name] = node_shared_ptr->get_parameter(this->plugin_name + ".kinematic_params." + param_name).as_double();
  }
}


void ParameterHandler::declare_and_load_mpc_components_list_and_params(const iic::KinematicInformation &kinematic_info){
  // declare and load param: mpc_components_list
  auto node_shared_ptr = this->node.lock();
  nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name + ".mpc_components_list", rclcpp::ParameterValue(kinematic_info.default_mpc_components));
  this->mpc_components_list = node_shared_ptr->get_parameter(this->plugin_name + ".mpc_components_list").as_string_array();

  // call python to export json with required params for the selected mpc_components
  std::filesystem::path iic_pure_pursuit_share = std::filesystem::path(ament_index_cpp::get_package_share_directory("iic_pure_pursuit"));
  std::filesystem::path python_script_dir = std::filesystem::path("python_casadi");
  std::filesystem::path mpc_components_dir = std::filesystem::path("mpc_components");
  std::filesystem::path python_script_mpc_components_utility        = iic_pure_pursuit_share / python_script_dir / mpc_components_dir / std::filesystem::path("mpc_components_utility.py");
  std::filesystem::path mpc_components_parameters_imformations_path = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("mpc_components_parameters_imformations.json");
  std::string python_args = " --mpc_components";
  for(const std::string & component_name: this->mpc_components_list){
    python_args += " "+component_name;
  }
  int returnCode = system(("python3 " + python_script_mpc_components_utility.string() + " export_mpc_component_parameter_information" + python_args).c_str());
  // RCLCPP_INFO(*(this->logger), "Executing command: %s", ("python3 " + python_script_mpc_components_utility.string() + " export_mpc_component_parameter_information" + python_args).c_str());
  if (returnCode == 0){
    RCLCPP_INFO(*(this->logger), "Successfully called %s to export infos about parameters, that are required for the selected mpc_components", python_script_mpc_components_utility.c_str());
  }else{
    RCLCPP_FATAL(*(this->logger), "Error while executing '%s' to export infos about parameters, that are required for the selected mpc_components", python_script_mpc_components_utility.c_str());
    std::string error_message("Error while executing '");
    error_message.append(python_script_mpc_components_utility);
    error_message.append("' to export infos about parameters, that are required for the selected mpc_components");
    throw std::runtime_error(error_message);
  }

  // parse mpc_components_parameters_imformations.json
  std::map<std::string, double> mpc_component_param_defaults;
  std::map<std::string, std::string> mpc_component_param_description; // optional
  std::ifstream ifs(mpc_components_parameters_imformations_path);
  nlohmann::json json_file = nlohmann::json::parse(ifs);
  for(const auto & [param_name, param_default] : json_file["default"].items()) {
    mpc_component_param_defaults[param_name] = param_default.get<double>();
  }
  for(const auto & [param_name, param_description] : json_file["description"].items()) {
    mpc_component_param_description[param_name] = param_description.get<std::string>();
  }

  // declare and load mpc_components_params. ... 
  for(const auto & [param_name, param_default] : mpc_component_param_defaults) {
    bool description_exists = mpc_component_param_description.find(param_name) != mpc_component_param_description.end();
    if(description_exists){
      rcl_interfaces::msg::ParameterDescriptor description = rcl_interfaces::msg::ParameterDescriptor{};
      description.description = mpc_component_param_description.at(param_name);
      nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name+".mpc_components_params."+param_name, rclcpp::ParameterValue(param_default), description);
    }else{
      nav2_util::declare_parameter_if_not_declared(node_shared_ptr, this->plugin_name+".mpc_components_params."+param_name, rclcpp::ParameterValue(param_default));
    }
    this->mpc_components_params[param_name] = node_shared_ptr->get_parameter(this->plugin_name+".mpc_components_params."+param_name).as_double();
  }
}

} // namespace iic_pure_pursuit


