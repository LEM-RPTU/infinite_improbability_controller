#include "iic_pure_pursuit/parameter_handler.hpp"

namespace iic_pure_pursuit{

ParameterHandler::ParameterHandler(){}

ParameterHandler::ParameterHandler(rclcpp_lifecycle::LifecycleNode::WeakPtr node_weak_ptr, std::string plugin_name){
    this->node = node_weak_ptr;
    this->plugin_name = plugin_name;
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
  this->kinematic_type = node_shared_ptr->get_parameter(this->plugin_name + ".kinematic_type").as_string();
}

} // namespace iic_pure_pursuit


