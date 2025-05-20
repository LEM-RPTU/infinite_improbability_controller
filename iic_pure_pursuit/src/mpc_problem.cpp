#include "iic_pure_pursuit/mpc_problem.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{

MPCproblem::MPCproblem(
  const iic_pure_pursuit::ParameterHandler & params,
  const iic::KinematicInformation & kinematic_info,
  const rclcpp::Time & now,
  rclcpp::Logger & logger
){

  this->kinematic_info = kinematic_info;
  this->params = params;
  this->logger = &logger;

  std::filesystem::path iic_pure_pursuit_share = std::filesystem::path(ament_index_cpp::get_package_share_directory("iic_pure_pursuit"));
  std::filesystem::path python_script_dir = std::filesystem::path("python_casadi");
  std::filesystem::path python_script_defining_mpc_problem = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("create_mpc_problem.py");
  std::filesystem::path exported_mpc_problem_definition    = iic_pure_pursuit_share / python_script_dir / std::filesystem::path("mpc_problem_definition.casadi");

  call_python_to_export_mpc_problem(python_script_defining_mpc_problem.string());
  load_mpc_problem_from_file(exported_mpc_problem_definition.string());

  initialize_variables(now);
}


void MPCproblem::initialize_variables(const rclcpp::Time & now){
  this->states_initial_guess = casadi::DM::zeros(this->kinematic_info.state_dimension, params.length_prediction_horizon+1);
  this->control_inputs_initial_guess = casadi::DM::zeros(this->kinematic_info.input_dimension, params.length_prediction_horizon);
  this->time_at_end_of_last_cycle = now - rclcpp::Duration(1000, 0); //initialize as if the last cycle was a long time ago
  this->state_at_end_of_last_cycle = casadi::DM::zeros(this->kinematic_info.state_dimension);
  this->input_since_last_cycle = casadi::DM::zeros(this->kinematic_info.input_dimension);
}


geometry_msgs::msg::TwistStamped MPCproblem::solve(nav_msgs::msg::Path & waypoints_in_planning_frame, const casadi::DM & initial_state, const iic::ReferencesToMPC & references, const iic::PolygonObstacles & polygon_obstacles){
  std::vector<casadi::DM> solver_inputs = {
    initial_state,
    references.reference_points,
    references.reference_velocities,
    states_initial_guess,
    control_inputs_initial_guess,
    references.time_dependent_weights,
    polygon_obstacles.obstacles_inequality_matrix,
    polygon_obstacles.obstacles_are_on,
    polygon_obstacles.edges_are_on,
    references.reference_heading_angles};
  std::vector<casadi::DM> solver_outputs = {};
  this->mpc_solver.call(solver_inputs, solver_outputs);
  casadi::DM optimal_control_inputs            = solver_outputs[0];
  casadi::DM optimal_states                    = solver_outputs[1];
  casadi::DM next_states_initial_guess         = solver_outputs[2];
  casadi::DM next_control_inputs_initial_guess = solver_outputs[3];
  casadi::DM cmd_vel_casadi_equivalent         = solver_outputs[4];
  this->latest_result.optimal_control_inputs = optimal_control_inputs;
  this->latest_result.optimal_states = optimal_states;

  // prepare for next cycle
  iic::set_initial_heading_between_zero_and_two_pi(next_states_initial_guess, this->params.length_prediction_horizon, this->kinematic_info);
  states_initial_guess = next_states_initial_guess;
  control_inputs_initial_guess = next_control_inputs_initial_guess;
  this->state_at_end_of_last_cycle = initial_state;
  for(int i=0; i<this->kinematic_info.input_dimension; i++){
    this->input_since_last_cycle(i) = optimal_control_inputs(i,0);
  }

  return get_cmd_vel(cmd_vel_casadi_equivalent);
}


nav_msgs::msg::Path MPCproblem::get_local_plan(rclcpp::Time now, const std::string & frame_id){
  nav_msgs::msg::Path local_plan;
  for(int k=0; k<(this->params.length_prediction_horizon+1); k++){
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame_id;
    pose.header.stamp = now;
    pose.pose.position.x = (double)this->latest_result.optimal_states(this->kinematic_info.state_index["x"],k);
    pose.pose.position.y = (double)this->latest_result.optimal_states(this->kinematic_info.state_index["y"],k);
    double heading_angle = (double)this->latest_result.optimal_states(this->kinematic_info.state_index["heading_angle"],k);
    pose.pose.orientation.w = cos(heading_angle/2.0);
    pose.pose.orientation.z = sin(heading_angle/2.0);
    local_plan.poses.push_back(pose);
  }
  local_plan.header.frame_id = frame_id;
  local_plan.header.stamp = now;
  return local_plan;
}


void MPCproblem::call_python_to_export_mpc_problem(std::string python_script_defining_mpc_problem){
  std::string python_args = "";
  if(params.use_rk4){
    python_args += " --use_rk4";
  }
  else{
    // default is euler-method
  } 
  if(params.use_max_cpu_time){
    //see https://coin-or.github.io/Ipopt/OPTIONS.html max_cpu_time
    python_args += " --use_max_cpu_time";
  }else{
    // 
  }
  python_args += " --mpc_cycle_time " + iic::num_2_str(params.mpc_cycle_time);
  python_args += " --length_prediction_horizon " + iic::num_2_str(params.length_prediction_horizon);
  python_args += " --state_const_tolerance " + iic::num_2_str(params.state_const_tolerance);
  python_args += " --w_slag_static_obstacles " + iic::num_2_str(params.w_slag_static_obstacles);
  python_args += " --max_number_obstacles " + iic::num_2_str(params.max_number_obstacles);
  python_args += " --max_number_verteces_per_obstacles " + iic::num_2_str(params.max_number_verteces_per_obstacles);
  python_args += " --sigmoid_scaling_const " + iic::num_2_str(params.sigmoid_scaling_const);
  python_args += " --kinematic_type " + params.kinematic_type;
  for(const auto & [param_name, param_value] : params.kinematic_params){
    python_args += " --" + param_name + " " + iic::num_2_str(param_value);
  }
  python_args += " --mpc_components";
  for(const std::string & component_name: this->params.mpc_components_list){
    python_args += " "+component_name;
  }
  for(const auto & [param_name, param_value] : this->params.mpc_components_params) {
    python_args += " --" + param_name + " " + iic::num_2_str(param_value);
  }
  // RCLCPP_INFO(*(this->logger), "Executing command: %s", ("python3 "+python_script_defining_mpc_problem + python_args).c_str());
  int returnCode = system(("python3 " + python_script_defining_mpc_problem + python_args).c_str());
  if (returnCode == 0){
    RCLCPP_INFO(*(this->logger), "Successfully called %s to create MPC problem", python_script_defining_mpc_problem.c_str());
  }else{
    RCLCPP_FATAL(*(this->logger), "Error while executing '%s' to generate MPC problem", python_script_defining_mpc_problem.c_str());
    std::string error_message("Error while executing '");
    error_message.append(python_script_defining_mpc_problem);
    error_message.append("' to generate MPC problem");
    throw std::runtime_error(error_message);
  }
}



void MPCproblem::load_mpc_problem_from_file(const std::string & exported_mpc_problem_definition){
  try{
    this->mpc_solver = iic::load_casadi_function(exported_mpc_problem_definition);
    RCLCPP_INFO(*(this->logger), "Successfully loaded MPC problem from file %s", exported_mpc_problem_definition.c_str());
  }catch (const std::exception & e) {
    RCLCPP_FATAL(*(this->logger), "Error: Failed to load MPC problem from file %s. Original exception: %s", exported_mpc_problem_definition.c_str(), e.what());
    std::string error_message("Error: Failed to load MPC problem from file ");
    error_message.append(exported_mpc_problem_definition);
    error_message.append(". Original exception: ");
    error_message.append(e.what());
    throw std::runtime_error(error_message);
  }
}


geometry_msgs::msg::TwistStamped MPCproblem::get_cmd_vel(const casadi::DM & cmd_vel_casadi_equivalent){
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.twist.linear.x = static_cast<double>(cmd_vel_casadi_equivalent(0));
  cmd_vel.twist.linear.y = static_cast<double>(cmd_vel_casadi_equivalent(1));
  cmd_vel.twist.linear.z = static_cast<double>(cmd_vel_casadi_equivalent(2));
  cmd_vel.twist.angular.x = static_cast<double>(cmd_vel_casadi_equivalent(3));
  cmd_vel.twist.angular.y = static_cast<double>(cmd_vel_casadi_equivalent(4));
  cmd_vel.twist.angular.z = static_cast<double>(cmd_vel_casadi_equivalent(5));
  return cmd_vel;
}

} // namespace iic


