#include "iic_pure_pursuit/pure_pursuit_iic.hpp" 
#include <iostream>

namespace nav2_iic{
void PurePursuitIIC::configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros){
  this->node = parent; 
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node = this->node.lock();

  this->costmap_ros = costmap_ros;  
  this->tf = tf;                    
  this->plugin_name = name;
  this->logger = node->get_logger(); 
  this->clock = node->get_clock();  

  this->params = iic_pure_pursuit::ParameterHandler(this->node, this->plugin_name);
  this->params.declare_parameters();
  this->params.load_parameters();

  // all OS path variables 
  std::filesystem::path iic_pure_pursuit_share = std::filesystem::path(ament_index_cpp::get_package_share_directory("iic_pure_pursuit"));
  std::filesystem::path python_script_dir = std::filesystem::path("python_casadi");
  std::filesystem::path python_file = std::filesystem::path("create_mpc_problem.py");
  std::filesystem::path script_path = iic_pure_pursuit_share / python_script_dir / python_file;
  std::filesystem::path mpc_casadi_file = std::filesystem::path(this->params.mpc_file_name + ".casadi");
  std::filesystem::path kinematic_casadi_file = std::filesystem::path(this->params.kinematic_file_name + ".casadi");
  std::filesystem::path mpc_file_path = iic_pure_pursuit_share / python_script_dir / mpc_casadi_file;
  std::filesystem::path kinematic_file_path = iic_pure_pursuit_share / python_script_dir / kinematic_casadi_file;
  std::filesystem::path kinematic_info_path = iic_pure_pursuit_share / python_script_dir / std::filesystem::path(this->params.kinematic_file_name + ".json");

  // create casadi function file using python_file located in python_script_dir
  bool success_saving_mpc_problem = iic::create_mpc_problem(params, script_path.string());
  // load casadi_file file located in python_script_dir
  if(success_saving_mpc_problem){
    RCLCPP_INFO(this->logger, "Successfully called %s to create MPC problem", script_path.string().c_str());
    this->mpcSolver_ = iic::load_casadi_function(mpc_file_path.string());
    this->kinematicModel_ = iic::load_casadi_function(kinematic_file_path.string());
    this->kinematic_info = iic::KinematicInformation();
    this->kinematic_info.load_from_config(kinematic_info_path.string());
    this->kinematic_info.check_for_necessary_entries(this->logger);
  }else{
    RCLCPP_FATAL(this->logger, "Could not create casadi function file saving to %s", script_path.string().c_str());
    //TODO: node should shut down elegantly here, throw exception?
  }

  /* How this should look in the end:
   * - ParameterHandler Constructor:
   *   - most of the parameters are declared and loaded (except kinematic_params).
   *     This is needed to know which kinematics should be used (e.g. differential drive or ackermann).
   * - KinematicInformation constructor:
   *   - call a python script to create and export kinematic_info including kinematic_parameters and their default values
   * - ParameterHandler declares ROS parameters for kinematic_params and loads them.
   * - KinematicInformation calls python script for exporting the time_discrete_model
   * - KinematicInformation loads time_discrete_model
   * - MPCproblem constructor:
   *   - initialize instances of PolygonObstacles and ReferenceToMPC which live inside it
   *   - call python script to generate and export mpc_solver
   *   - load mpc_solver from file
   */

  // Creating Publishers and Services
  relevant_poses_of_global_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("relevant_poses_of_global_plan", 1);
  computation_time_pub_ = node->create_publisher<std_msgs::msg::Float64>("computation_time", 1);
  give_waypoints_to_mpc_srv = node->create_service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>("give_waypoints_to_mpc", std::bind(&PurePursuitIIC::store_waypoints, this, std::placeholders::_1, std::placeholders::_2));
  local_path_pub = node->create_publisher<nav_msgs::msg::Path>("local_plan", 10);

  // set all other class attributss
  this->waypoints = nav_msgs::msg::Path();
  this->states_initial_guess = casadi::DM::zeros(this->kinematic_info.state_dimension, this->params.length_prediction_horizon+1);
  this->control_inputs_initial_guess = casadi::DM::zeros(this->kinematic_info.input_dimension, this->params.length_prediction_horizon);
  this->time_at_end_of_last_cycle = this->node.lock()->get_clock()->now() - rclcpp::Duration(1000, 0); //initialize as if the last cycle was a long time ago
  this->state_at_end_of_last_cycle = casadi::DM::zeros(this->kinematic_info.state_dimension);
  this->input_since_last_cycle = casadi::DM::zeros(this->kinematic_info.input_dimension);

  this->references = iic::ReferencesToMPC(
    this->params.desired_velocity,
    this->params.mpc_cycle_time,
    this->params.length_prediction_horizon
  );

  // initializing costmap converter
  frame_id_ = costmap_ros->getGlobalFrameID();
  marker_pub_ = node->create_publisher<visualization_msgs::msg::Marker>("obstacles_as_polygons", 10);
  marker_pub_expanded_obstacles = node->create_publisher<visualization_msgs::msg::Marker>("expanded_obstacles_as_polygons", 10);


  double min_angle = 80.0 * M_PI/180.0 ; // TODO: make parameter
  this->polygon_obstacles = std::make_shared<iic::PolygonObstacles>(this->costmap_ros, this->logger, this->node, min_angle, this->params.max_number_obstacles, this->params.max_number_verteces_per_obstacles, node->get_namespace());
}

void PurePursuitIIC::cleanup(){
  RCLCPP_INFO(logger, "Cleaning up controller: %s of type nav2_iic::PurePursuitIIC", this->plugin_name.c_str());
  relevant_poses_of_global_plan_pub_.reset();
  computation_time_pub_.reset();
  this->polygon_obstacles->costmap_converter->stopWorker();
}

void PurePursuitIIC::activate(){
  RCLCPP_INFO(logger, "Activating controller: %s of type nav2_iic::PurePursuitIIC\"  ", this->plugin_name.c_str());
  relevant_poses_of_global_plan_pub_->on_activate();
  computation_time_pub_->on_activate();
}

void PurePursuitIIC::deactivate(){
  RCLCPP_INFO(logger, "Dectivating controller: %s of type nav2_iic::PurePursuitIIC\"  ", this->plugin_name.c_str());
  relevant_poses_of_global_plan_pub_->on_deactivate();
  computation_time_pub_->on_deactivate();
}

geometry_msgs::msg::TwistStamped PurePursuitIIC::computeVelocityCommands(const geometry_msgs::msg::PoseStamped &pose, const geometry_msgs::msg::Twist &, nav2_core::GoalChecker *){
  std::chrono::steady_clock::time_point begin_cycle = std::chrono::steady_clock::now();

  // transformations
  geometry_msgs::msg::PoseStamped pose_in_planning_frame;
  if( ! iic::transformPose(tf, this->frame_id_, pose, pose_in_planning_frame, this->transform_tolerance))
    RCLCPP_ERROR(logger, "Error while transforming current pose");
  if( ! iic::transformPath(tf, this->frame_id_, this->global_plan, this->global_plan_in_planning_frame, this->transform_tolerance)) // even if the global_plan stayed the same between the cycles, the transformation could have changed in the meantime
    RCLCPP_ERROR(logger, "Error while transforming global plan");
  if( ! iic::transformPath(tf, this->frame_id_, this->waypoints, this->waypoints_in_planning_frame, this->transform_tolerance)) // even if the waypoints stayed the same between the cycles, the transformation could have changed in the meantime
    RCLCPP_ERROR(logger, "Error while transforming waypoints");

  // estimate state at end of this cycle to compensate for computation time
  casadi::DM kinematic_params = casadi::DM::zeros(this->kinematic_info.parameter_dimension); // TODO: transfer this from Python to here and actually declare ROS parameters
  casadi::DM initial_state = iic::get_estimated_state_at_end_of_cycle(
    this->state_at_end_of_last_cycle,
    this->time_at_end_of_last_cycle,
    this->input_since_last_cycle,
    pose_in_planning_frame,
    this->params.mpc_cycle_time,
    this->params.expected_computation_time,
    this->kinematic_info,
    this->kinematicModel_,
    kinematic_params,
    this->params.compensate_computation_time,
    this->node
  );
  iic::adapt_pose_according_to_state(pose_in_planning_frame.pose, initial_state, this->kinematic_info); // for calculating the reference poses and prioritising the obstacles, the pose corresponding to time step 0 (at end of cycle) is needed
  this->references.update(
    pose_in_planning_frame,
    this->global_plan_in_planning_frame);
  this->relevant_poses_of_global_plan_pub_->publish(this->references.reference_poses_as_path);
  casadi::DM weights_k = this->references.get_time_dependent_weights(this->waypoints_in_planning_frame, this->params.w_k_at_waypoints);
  iic::set_initial_heading_between_zero_and_two_pi(states_initial_guess, this->params.length_prediction_horizon); 


  this->polygon_obstacles->update(pose_in_planning_frame);
  this->marker_pub_->publish(this->polygon_obstacles->get_unprocessed_polygons_as_marker());
  this->marker_pub_expanded_obstacles->publish(this->polygon_obstacles->get_processed_polygons_as_marker());


  // solve MPC problem
  std::vector<casadi::DM> solver_inputs = {
    initial_state,
    this->references.reference_points,
    this->references.reference_velocities,
    states_initial_guess,
    control_inputs_initial_guess,
    weights_k,
    polygon_obstacles->obstacles_inequality_matrix,
    polygon_obstacles->obstacles_are_on,
    polygon_obstacles->edges_are_on,
    this->references.reference_heading_angles};
  std::vector<casadi::DM> solver_outputs = {};
  mpcSolver_.call(solver_inputs, solver_outputs);
  casadi::DM optimal_control_inputs = solver_outputs[0];
  casadi::DM optimal_states = solver_outputs[1];
  casadi::DM next_states_initial_guess = solver_outputs[2];
  casadi::DM next_control_inputs_initial_guess = solver_outputs[3];
  double optimal_vel_linear_for_k_1  = (double)optimal_states(this->kinematic_info.state_index["linear_velocity"], 1);
  double optimal_vel_angular_for_k_1 = (double)optimal_states(this->kinematic_info.state_index["angular_velocity"], 1);
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.twist.linear.x = optimal_vel_linear_for_k_1;
  cmd_vel.twist.angular.z = optimal_vel_angular_for_k_1;

  // prepare for next cycle
  states_initial_guess = next_states_initial_guess;
  control_inputs_initial_guess = next_control_inputs_initial_guess;
  this->state_at_end_of_last_cycle = initial_state;
  for(int i=0; i<this->kinematic_info.input_dimension; i++){
    this->input_since_last_cycle(i) = optimal_control_inputs(i,0);
  }

  // convert and publish local plan
  nav_msgs::msg::Path local_plan;
  for(int k=0; k<(this->params.length_prediction_horizon+1); k++){
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = this->frame_id_;
    pose.header.stamp = this->node.lock()->get_clock()->now();
    pose.pose.position.x = (double)optimal_states(this->kinematic_info.state_index["x"],k);
    pose.pose.position.y = (double)optimal_states(this->kinematic_info.state_index["y"],k);
    double heading_angle = (double)optimal_states(this->kinematic_info.state_index["heading_angle"],k);
    pose.pose.orientation.w = cos(heading_angle/2.0);
    pose.pose.orientation.z = sin(heading_angle/2.0);
    local_plan.poses.push_back(pose);
  }
  local_plan.header.frame_id = this->frame_id_;
  local_plan.header.stamp = this->node.lock()->get_clock()->now();
  local_path_pub->publish(local_plan);

  // publish and log computation time
  std::chrono::steady_clock::time_point end_cycle = std::chrono::steady_clock::now();
  auto computation_time = std::chrono::duration_cast<std::chrono::microseconds>(end_cycle - begin_cycle).count();
  std_msgs::msg::Float64 computation_time_msg;
  computation_time_msg.data = int(computation_time) * 1e-6;
  computation_time_pub_->publish(computation_time_msg);

  // wait if computation was faster than expected
  if(this->params.compensate_computation_time){
    std::chrono::microseconds expected_computation_time_duration((int)(this->params.expected_computation_time / (1e-6)));
    std::this_thread::sleep_until(begin_cycle + expected_computation_time_duration);
  }else{
    // nothing
  }

  rclcpp::Time now = this->node.lock()->get_clock()->now();
  cmd_vel.header.stamp = now;
  this->time_at_end_of_last_cycle = now;
  return cmd_vel;
}


void PurePursuitIIC::setPlan(const nav_msgs::msg::Path &path){
  this->global_plan = path;
}


void PurePursuitIIC::setSpeedLimit(const double & speed_limit, const bool & percentage){
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    this->params.desired_velocity = this->params.desired_velocity;
  }else{
    if (percentage){
      // speed limit is passed as percentage, but 50.0 is 50%, not 0.5 is 50%, hence divide by 100. Some design-decision, huh ...?
      this->params.desired_velocity = (speed_limit/100.0) * this->params.desired_velocity;
    }else{
      this->params.desired_velocity = speed_limit;
    }
  }
}


void PurePursuitIIC::store_waypoints(const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request::SharedPtr request, const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Response::SharedPtr response){
  this->waypoints = request->waypoints;
}


} // namespace nav2_iic

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(nav2_iic::PurePursuitIIC, nav2_core::Controller)
