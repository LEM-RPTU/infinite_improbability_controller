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

  // declare all parameter
  nav2_util::declare_parameter_if_not_declared(node, "controller_frequency", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".transform_tolerance", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".length_prediction_horizon", rclcpp::ParameterValue(15));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".use_rk4", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".use_max_cpu_time", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".compensate_computation_time", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".expected_computation_time", rclcpp::ParameterValue(50e-3));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".mpc_file_name", rclcpp::ParameterValue("mpc_problem"));   
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".kinematic_file_name", rclcpp::ParameterValue("kinematic"));   
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".state_const_tolerance", rclcpp::ParameterValue(1.0e-9));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".desired_velocity", rclcpp::ParameterValue(0.5));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".max_linear_velocity", rclcpp::ParameterValue(0.7));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".max_angular_velocity", rclcpp::ParameterValue(0.3));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".max_linear_acceleration", rclcpp::ParameterValue(0.7));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".max_angular_acceleration", rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_pos", rclcpp::ParameterValue(100.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_heading", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_lin_vel", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_lin_acc", rclcpp::ParameterValue(1.0e+4));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_ang_acc", rclcpp::ParameterValue(500.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_radius", rclcpp::ParameterValue(0.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_avoid_getting_stuck", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_slag_static_obstacles", rclcpp::ParameterValue(1.0e6));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".w_k_at_waypoints", rclcpp::ParameterValue(300.0));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".max_number_obstacles", rclcpp::ParameterValue(8));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".max_number_verteces_per_obstacles", rclcpp::ParameterValue(8));
  nav2_util::declare_parameter_if_not_declared(node, this->plugin_name + ".sigmoid_scaling_const", rclcpp::ParameterValue(7.0));

  // set all class attributss
  this->length_prediction_horizon = node->get_parameter(this->plugin_name + ".length_prediction_horizon").as_int();
  this->compensate_computation_time = node->get_parameter(this->plugin_name + ".compensate_computation_time").as_bool();
  this->expected_computation_time = node->get_parameter(this->plugin_name + ".expected_computation_time").as_double();
  this->desired_velocity = node->get_parameter(this->plugin_name + ".desired_velocity").as_double();
  this->mpc_file_name = node->get_parameter(this->plugin_name + ".mpc_file_name").as_string();
  this->kinematic_file_name = node->get_parameter(this->plugin_name + ".kinematic_file_name").as_string();
  this->mpc_cycle_time = 1.0 / node->get_parameter("controller_frequency").as_double();
  this->transform_tolerance = rclcpp::Duration::from_seconds(node->get_parameter(this->plugin_name + ".transform_tolerance").as_double());
  this->vel_linear_at_end_of_computation = 0.0;
  this->vel_angular_at_end_of_computation = 0.0;
  this->waypoints = nav_msgs::msg::Path();
  this->states_initial_guess = casadi::DM::zeros(5, length_prediction_horizon+1);
  this->control_inputs_initial_guess = casadi::DM::zeros(2, length_prediction_horizon);
  this->weight_k_at_waypoints = node->get_parameter(this->plugin_name + ".w_k_at_waypoints").as_double();
  this->max_number_obstacles = node->get_parameter(this->plugin_name + ".max_number_obstacles").as_int();
  this->max_number_verteces_per_obstacles = node->get_parameter(this->plugin_name + ".max_number_verteces_per_obstacles").as_int();

  // fill struct with parameters that will be handed over to the python script
  this->mpc_parameters.mpc_cycle_time = this->mpc_cycle_time;  
  this->mpc_parameters.prediction_horizon = this->length_prediction_horizon;
  this->mpc_parameters.mpc_file_name = this->mpc_file_name;
  this->mpc_parameters.kinematic_file_name = this->kinematic_file_name;
  this->mpc_parameters.state_const_tolerance = node->get_parameter(this->plugin_name + ".state_const_tolerance").as_double();
  this->mpc_parameters.max_linear_velocity = node->get_parameter(this->plugin_name + ".max_linear_velocity").as_double();
  this->mpc_parameters.max_angular_velocity = node->get_parameter(this->plugin_name + ".max_angular_velocity").as_double();
  this->mpc_parameters.max_linear_acceleration = node->get_parameter(this->plugin_name + ".max_linear_acceleration").as_double();
  this->mpc_parameters.max_angular_acceleration = node->get_parameter(this->plugin_name + ".max_angular_acceleration").as_double();
  this->mpc_parameters.weight_position = node->get_parameter(this->plugin_name + ".w_pos").as_double();
  this->mpc_parameters.weight_heading = node->get_parameter(this->plugin_name + ".w_heading").as_double();
  this->mpc_parameters.weight_linear_velocity = node->get_parameter(this->plugin_name + ".w_lin_vel").as_double();
  this->mpc_parameters.weight_linear_acceleration = node->get_parameter(this->plugin_name + ".w_lin_acc").as_double();
  this->mpc_parameters.weight_angular_acceleration = node->get_parameter(this->plugin_name + ".w_ang_acc").as_double();
  this->mpc_parameters.weight_radius = node->get_parameter(this->plugin_name + ".w_radius").as_double();
  this->mpc_parameters.weight_avoid_getting_stuck = node->get_parameter(this->plugin_name + ".w_avoid_getting_stuck").as_double();
  this->mpc_parameters.weight_slag_static_obstacles = node->get_parameter(this->plugin_name + ".w_slag_static_obstacles").as_double();
  this->mpc_parameters.use_runge_kutta_4 = node->get_parameter(this->plugin_name + ".use_rk4").as_bool();
  this->mpc_parameters.use_max_cpu_time = node->get_parameter(this->plugin_name + ".use_max_cpu_time").as_bool();
  this->mpc_parameters.max_number_obstacles = node->get_parameter(this->plugin_name + ".max_number_obstacles").as_int();
  this->mpc_parameters.max_number_verteces_per_obstacles = node->get_parameter(this->plugin_name + ".max_number_verteces_per_obstacles").as_int();
  this->mpc_parameters.sigmoid_scaling_const = node->get_parameter(this->plugin_name + ".sigmoid_scaling_const").as_double();

  // all OS path variables 
  std::filesystem::path iic_pure_pursuit_share = std::filesystem::path(ament_index_cpp::get_package_share_directory("iic_pure_pursuit"));
  std::filesystem::path python_script_dir = std::filesystem::path("python_casadi");
  std::filesystem::path python_file = std::filesystem::path("create_mpc_problem.py");
  std::filesystem::path script_path = iic_pure_pursuit_share / python_script_dir / python_file;
  std::filesystem::path mpc_casadi_file = std::filesystem::path(mpc_file_name + ".casadi");
  std::filesystem::path kinematic_casadi_file = std::filesystem::path(kinematic_file_name + ".casadi");
  std::filesystem::path mpc_file_path = iic_pure_pursuit_share / python_script_dir / mpc_casadi_file;
  std::filesystem::path kinematic_file_path = iic_pure_pursuit_share / python_script_dir / kinematic_casadi_file;

  // create casadi function file using python_file located in python_script_dir
  bool success_saving_mpc_problem = mpc_problem::create_mpc_problem(mpc_parameters, script_path.string());
  // load casadi_file file located in python_script_dir
  if(success_saving_mpc_problem){
    RCLCPP_INFO(this->logger, "Successfully called %s to create MPC problem", script_path.string().c_str());
    this->mpcSolver_ = mpc_problem::load_casadi_function(mpc_file_path.string());
    this->kinematicModel_ = mpc_problem::load_casadi_function(kinematic_file_path.string());
  }else{
    RCLCPP_FATAL(this->logger, "Could not create casadi function file saving to %s", script_path.string().c_str());
    //TODO: node should shut down elegantly here, throw exception?
  }

  // Creating Publishers and Services
  relevant_poses_of_global_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("relevant_poses_of_global_plan", 1);
  computation_time_pub_ = node->create_publisher<std_msgs::msg::Float64>("computation_time", 1);
  give_waypoints_to_mpc_srv = node->create_service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>("give_waypoints_to_mpc", std::bind(&PurePursuitIIC::store_waypoints, this, std::placeholders::_1, std::placeholders::_2));
  local_path_pub = node->create_publisher<nav_msgs::msg::Path>("local_plan", 10);

  // initializing costmap converter
  std::string odom_topic = "odom"; // TODO: make parameter
  double rate = 5.0; // TODO: make parameter (or multiple of controller frequency)
  costmap_converter_ = std::make_shared<costmap_converter::CostmapToPolygonsDBSMCCH>();
  intra_proc_node.reset(
    new rclcpp::Node("costmap_converter", node->get_namespace(),
    rclcpp::NodeOptions()));
  costmap_ = costmap_ros->getCostmap();
  frame_id_ = costmap_ros->getGlobalFrameID();
  costmap_converter_->setOdomTopic(odom_topic);
  costmap_converter_->initialize(intra_proc_node);
  costmap_converter_->setCostmap2D(costmap_);
  costmap_converter_->startWorker(std::make_shared<rclcpp::Rate>(rate), costmap_, true);
  marker_pub_ = node->create_publisher<visualization_msgs::msg::Marker>("obstacles_as_polygons", 10);
  marker_pub_expanded_obstacles = node->create_publisher<visualization_msgs::msg::Marker>("expanded_obstacles_as_polygons", 10);
}

void PurePursuitIIC::cleanup(){
  RCLCPP_INFO(logger, "Cleaning up controller: %s of type nav2_iic::PurePursuitIIC", this->plugin_name.c_str());
  relevant_poses_of_global_plan_pub_.reset();
  computation_time_pub_.reset();
  costmap_converter_->stopWorker();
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

  // transform current pose
  geometry_msgs::msg::PoseStamped pose_in_map;
  iic::transformPose(tf, "map", pose, pose_in_map, this->transform_tolerance);

  // estimate state at end of this cycle to compensate for computation time
  casadi::DM initial_state;
  casadi::DM state_at_start_of_cycle = casadi::DM::zeros(5);
  state_at_start_of_cycle(0) = pose_in_map.pose.position.x;
  state_at_start_of_cycle(1) = pose_in_map.pose.position.y;
  state_at_start_of_cycle(2) = iic::get_heading_angle(pose_in_map);
  if(this->compensate_computation_time){
    state_at_start_of_cycle(3) = vel_linear_at_end_of_computation - this->expected_computation_time * this->currently_applied_acceleration_linear;
    state_at_start_of_cycle(4) = vel_angular_at_end_of_computation - this->expected_computation_time * this->currently_applied_acceleration_angular;
    casadi::DM control_inputs = casadi::DM::zeros(2);
    control_inputs(0) = this->currently_applied_acceleration_linear;
    control_inputs(1) = this->currently_applied_acceleration_angular;
    casadi::DM kinematic_params = casadi::DM::zeros(0);
    std::vector<casadi::DM> kinematic_model_inputs = {state_at_start_of_cycle, control_inputs, this->expected_computation_time, kinematic_params};
    std::vector<casadi::DM> kinematic_model_outputs;
    this->kinematicModel_.call(kinematic_model_inputs, kinematic_model_outputs);
    casadi::DM state_at_ed_of_cycle = kinematic_model_outputs[0];
    // TODO: put this simulation / estimation in a seperate function and maybe simulate state_at_ed_of_cycle in multiple but therefore smaller time steps for better precision
    state_at_ed_of_cycle(3) = vel_linear_at_end_of_computation; // should be more precise, since simulating with the kinematicModel_ is only an estimation
    state_at_ed_of_cycle(4) = vel_angular_at_end_of_computation;
    double pi = 3.14159265359;
    state_at_ed_of_cycle(2) = std::fmod((double)state_at_ed_of_cycle(2)+2.0*pi, 2.0*pi); // heading_angle in interval [0, 2pi]
    initial_state = state_at_ed_of_cycle;
    pose_in_map.pose.position.x = (double)initial_state(0);
    pose_in_map.pose.position.y = (double)initial_state(1);
    // TODO: also update pose_in_map.pose.orientation based on heading_angle for completness (not used yet)
  }else{
    state_at_start_of_cycle(3) = vel_linear_at_end_of_computation;
    state_at_start_of_cycle(4) = vel_angular_at_end_of_computation;
    initial_state = state_at_start_of_cycle;
  }

  // get reference for: position, heading, velocity
  std::vector<bool> goal_pose_should_be_reached_at_given_step;
  nav_msgs::msg::Path referencePoses = this->get_reference_poses_from_global_plan(pose_in_map, goal_pose_should_be_reached_at_given_step);
  casadi::DM reference_heading_angles = iic::get_reference_heading_angles(referencePoses, goal_pose_should_be_reached_at_given_step);
  this->relevant_poses_of_global_plan_pub_->publish(referencePoses);
  casadi::DM reference_velocity = casadi::DM::ones(1, length_prediction_horizon + 1);
  for(int k=0; k<(length_prediction_horizon+1); k++){
    if(goal_pose_should_be_reached_at_given_step[k])
      reference_velocity(0,k) = 0.0;
    else
      reference_velocity(0,k) = this->desired_velocity;
  }

  // determine weights depending on waypoints.
  casadi::DM weights_k = casadi::DM::ones(this->length_prediction_horizon + 1);
  bool navigating_through_waypoints = this->waypoints.poses.size() > 0;
  if(navigating_through_waypoints){
    iic::increase_weigths_k_at_waypoints(weights_k, this->weight_k_at_waypoints, this->length_prediction_horizon, this->mpc_cycle_time, this->waypoints, referencePoses, this->desired_velocity);
  }else{
    // nothing
  }
  
  // correct heading of initial guess of states to be within [0, 2pi]
  // initial_guess passed by reference
  iic::set_initial_heading_between_zero_and_two_pi(states_initial_guess, length_prediction_horizon); 
  // 
  casadi::DM reference_points = casadi::DM::ones(2, length_prediction_horizon + 1);
  for(int k=0; k<(length_prediction_horizon+1); k++){
    reference_points(0,k) = referencePoses.poses[k].pose.position.x;
    reference_points(1,k) = referencePoses.poses[k].pose.position.y;
  }

  // detect obstacles as polygons
  costmap_converter_msgs::msg::ObstacleArrayMsg obstacles = *(costmap_converter_->getObstacles());
  // obstacles.obstacles.clear(); // TODO: for degub only --------------------------------------------------------------------------------------------------
  add_test_polygon(obstacles); // TODO: for degub only --------------------------------------------------------------------------------------------------
  marker_pub_->publish(obstacleArrayMsg_to_Marker(frame_id_, obstacles));
  if(frame_id_ != "map")
    RCLCPP_ERROR(logger, "the parameter 'global_frame' of the local_costmap has to be 'map', but currently it is set to '%s'. (This should be implemented in the future)", frame_id_.c_str());
  // if(obstacles.obstacles[0].header.frame_id != frame_id_)
  //   RCLCPP_ERROR(logger, "The obstacles (from costmap_converter) are given in frame '%s'. If this error happens, I have implement converting every point of the received obstacles", obstacles.obstacles[0].header.frame_id.c_str());
  double minimum_distance_between_vertices = intra_proc_node->get_parameter("PolygonDBSMCCH.convex_hull_min_pt_separation").as_double();
  minimum_distance_between_vertices = std::max<double>(minimum_distance_between_vertices, 0.02); // define a minimum even if the parameter is defined as 0.0
  expressAllObstaclesAsPolygons(obstacles, minimum_distance_between_vertices);
  double min_angle = 80.0 * M_PI/180.0 ; // TODO: make parameter
  removeSmallAnglesInPolygons(obstacles, minimum_distance_between_vertices, min_angle);
  // TODO: check whether the points go counterclockwise around the (convex) polygon. Otherwise invert the order.
  sort_obstacles_by_distance(obstacles, pose_in_map); // for later priotisising the close obstacles, if the number of considered obstacles is limited
  double min_distance_to_polygon = 0.3; // TODO: calculate this variable based on costmap (based on parameter footprint and footprint_padding)
  auto expanded_obstacles = getExpandedObstacles(obstacles, min_distance_to_polygon);
  auto expanded_obstacles_as_marker = obstacleArrayMsg_to_Marker(frame_id_, expanded_obstacles);
  expanded_obstacles_as_marker.color.r = 1.0;
  expanded_obstacles_as_marker.color.g = 0.0;
  expanded_obstacles_as_marker.color.b = 0.0;
  marker_pub_expanded_obstacles->publish(expanded_obstacles_as_marker);
  casadi::DM obstacles_are_on = casadi::DM::zeros(this->max_number_obstacles);
  casadi::DM edges_are_on = casadi::DM::zeros(this->max_number_obstacles, this->max_number_verteces_per_obstacles);
  casadi::DM obstacles_inequality_matrix = get_obstacles_inequality_matrix(expanded_obstacles, obstacles_are_on, edges_are_on);
  norm_obstacles_inequality_matrix(obstacles_inequality_matrix, edges_are_on);


  // solve MPC problem
  std::vector<casadi::DM> solver_inputs = {initial_state, reference_points, reference_velocity, states_initial_guess, control_inputs_initial_guess, weights_k, obstacles_inequality_matrix, obstacles_are_on, edges_are_on, reference_heading_angles};
  std::vector<casadi::DM> solver_outputs = {};
  mpcSolver_.call(solver_inputs, solver_outputs);
  casadi::DM optimal_control_inputs = solver_outputs[0];
  casadi::DM optimal_states = solver_outputs[1];
  casadi::DM next_states_initial_guess = solver_outputs[2];
  casadi::DM next_control_inputs_initial_guess = solver_outputs[3];
  double optimal_vel_linear_for_k_1  = (double)optimal_states(3, 1);
  double optimal_vel_angular_for_k_1 = (double)optimal_states(4, 1);
  geometry_msgs::msg::TwistStamped cmd_vel;
  cmd_vel.twist.linear.x = optimal_vel_linear_for_k_1;
  cmd_vel.twist.angular.z = optimal_vel_angular_for_k_1;

  // prepare for next cycle
  states_initial_guess = next_states_initial_guess;
  control_inputs_initial_guess = next_control_inputs_initial_guess;
  vel_linear_at_end_of_computation = optimal_vel_linear_for_k_1;
  vel_angular_at_end_of_computation = optimal_vel_angular_for_k_1;
  currently_applied_acceleration_linear = (double)optimal_control_inputs(0,0);
  currently_applied_acceleration_angular = (double)optimal_control_inputs(1,0);

  // convert and publish local plan
  nav_msgs::msg::Path local_plan;
  for(int k=0; k<(this->length_prediction_horizon+1); k++){
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.header.stamp = this->node.lock()->get_clock()->now();
    pose.pose.position.x = (double)optimal_states(0,k);
    pose.pose.position.y = (double)optimal_states(1,k);
    double heading_angle = (double)optimal_states(3,k);
    pose.pose.orientation.w = cos(heading_angle/2.0);
    pose.pose.orientation.z = sin(heading_angle/2.0);
    local_plan.poses.push_back(pose);
  }
  local_plan.header.frame_id = "map";
  local_plan.header.stamp = this->node.lock()->get_clock()->now();
  local_path_pub->publish(local_plan);

  // publish and log computation time
  std::chrono::steady_clock::time_point end_cycle = std::chrono::steady_clock::now();
  auto computation_time = std::chrono::duration_cast<std::chrono::microseconds>(end_cycle - begin_cycle).count();
  std_msgs::msg::Float64 computation_time_msg;
  computation_time_msg.data = int(computation_time) * 1e-6;
  computation_time_pub_->publish(computation_time_msg);

  // wait if computation was faster than expected
  if(this->compensate_computation_time){
    std::chrono::microseconds expected_computation_time_duration((int)(this->expected_computation_time / (1e-6)));
    std::this_thread::sleep_until(begin_cycle + expected_computation_time_duration);
  }else{
    // nothing
  }

  cmd_vel.header.stamp = this->node.lock()->get_clock()->now();
  return cmd_vel;
}

void PurePursuitIIC::setPlan(const nav_msgs::msg::Path &path){
  this->global_plan = path;
}

void PurePursuitIIC::setSpeedLimit(const double & speed_limit, const bool & percentage){
  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    this->desired_velocity = node.lock()->get_parameter(this->plugin_name + ".desired_velocity").as_double();
  }else{
    if (percentage){
      // speed limit is passed as percentage, but 50.0 is 50%, not 0.5 is 50%, hence divide by 100. Some design-decision, huh ...?
      this->desired_velocity = (speed_limit/100.0) * node.lock()->get_parameter(this->plugin_name + ".desired_velocity").as_double();
    }else{
      this->desired_velocity = speed_limit;
    }
  }
}

void PurePursuitIIC::store_waypoints(const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request::SharedPtr request, const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Response::SharedPtr response){
  waypoints = request->waypoints;
}

/**
 * @brief Extracts reference poses from the global plan for MPC.
 * 
 * The global plan consists of a dense list of poses without time stamps. 
 * This function selects and times these poses based on the current robot position 
 * and a reference velocity to provide time-spaced poses for Model Predictive Control (MPC).
 *
 * @param pose_in_map The current pose of the robot in the map frame.
 */
nav_msgs::msg::Path PurePursuitIIC::get_reference_poses_from_global_plan(const geometry_msgs::msg::PoseStamped &pose_in_map, std::vector<bool> &goal_pose_should_be_reached_at_given_step) const{
  nav_msgs::msg::Path referencePoses;
  goal_pose_should_be_reached_at_given_step.clear();
  int planLength = this->global_plan.poses.size();
  /** find the closest pose of the global plan to the current pose.
    This is the reference position for k=0
  */  
  int indexClosest = 0;
  double smallestDist = 1e9;
  for (int i = 0; i < planLength; i++){
    double dist = nav2_util::geometry_utils::euclidean_distance(global_plan.poses[i].pose, pose_in_map.pose);
    if (dist < smallestDist){
      indexClosest = i;
      smallestDist = dist;
    }else if(dist > 1.5*smallestDist){
      // I can stop the search, if the distance gets larger again.
      break;
    }else{
      // nothing
    }
  }
  //fill up referencePoses with poses, so that the distance between them matches the desired distance
  referencePoses.header.frame_id = "map";
  referencePoses.poses.push_back(global_plan.poses[indexClosest]); // reference position for k=0
  goal_pose_should_be_reached_at_given_step.push_back(false);
  double desired_distance = desired_velocity * this->mpc_cycle_time;
  double path_length = 0.0; // length in meter (not number of entries)
  int k = 1; // already found reference for k=0, so I start at k=1
  for(int i = indexClosest+1; ((i < planLength) & (k <= length_prediction_horizon)); i++){
    path_length += nav2_util::geometry_utils::euclidean_distance(global_plan.poses[i], global_plan.poses[i-1]);
    if(path_length > k * desired_distance){
      referencePoses.poses.push_back(global_plan.poses[i]);
      goal_pose_should_be_reached_at_given_step.push_back(false);
      k++;
    }else{
      // nothing
    }
  }
  // if global_plan_ is too short, fill up until we have N+1 reference points
  while(referencePoses.poses.size() < (unsigned long int)length_prediction_horizon + 1){ 
    referencePoses.poses.push_back(global_plan.poses[planLength-1]);
    goal_pose_should_be_reached_at_given_step.push_back(true);
  }
  return referencePoses;
}

visualization_msgs::msg::Marker PurePursuitIIC::obstacleArrayMsg_to_Marker( // copied from standalone-node of costmap_converter
    const std::string &frame_id,
    const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) {
  visualization_msgs::msg::Marker line_list;
  line_list.header.frame_id = frame_id;
  line_list.header.stamp = this->node.lock()->get_clock()->now();
  line_list.ns = "Polygons";
  line_list.action = visualization_msgs::msg::Marker::ADD;
  line_list.pose.orientation.w = 1.0;

  line_list.id = 0;
  line_list.type = visualization_msgs::msg::Marker::LINE_LIST;

  line_list.scale.x = 0.1;
  line_list.color.g = 1.0;
  line_list.color.a = 1.0;

  for (const auto &obstacle : obstacles.obstacles) {
    for (int j = 0; j < (int)obstacle.polygon.points.size() - 1; ++j) {
      geometry_msgs::msg::Point line_start;
      line_start.x = obstacle.polygon.points[j].x;
      line_start.y = obstacle.polygon.points[j].y;
      line_list.points.push_back(line_start);
      geometry_msgs::msg::Point line_end;
      line_end.x = obstacle.polygon.points[j + 1].x;
      line_end.y = obstacle.polygon.points[j + 1].y;
      line_list.points.push_back(line_end);
    }
    // close loop for current polygon
    if (!obstacle.polygon.points.empty() &&
        obstacle.polygon.points.size() != 2) {
      geometry_msgs::msg::Point line_start;
      line_start.x = obstacle.polygon.points.back().x;
      line_start.y = obstacle.polygon.points.back().y;
      line_list.points.push_back(line_start);
      if (line_list.points.size() % 2 != 0) {
        geometry_msgs::msg::Point line_end;
        line_end.x = obstacle.polygon.points.front().x;
        line_end.y = obstacle.polygon.points.front().y;
        line_list.points.push_back(line_end);
      }
    }
  }
  return line_list;
}


costmap_converter_msgs::msg::ObstacleArrayMsg PurePursuitIIC::getExpandedObstacles(const costmap_converter_msgs::msg::ObstacleArrayMsg &original_obstacles, double distance_to_shift_edges){costmap_converter_msgs::msg::ObstacleArrayMsg expanded_obstacles;
  expanded_obstacles.header = original_obstacles.header;
  for(const auto &obst : original_obstacles.obstacles){
    auto original_polygon = obst.polygon;
    int number_vertices = original_polygon.points.size();
    if(number_vertices < 3){
      RCLCPP_ERROR(logger, "Got an circle or line (%i points) as an obstacle instead of a polygon. At this point in the code, this shouldn't happen any more", number_vertices);
      continue;
    }
    costmap_converter_msgs::msg::ObstacleMsg expanded_obstacle;
    expanded_obstacle.header = expanded_obstacle.header;
    geometry_msgs::msg::Point32 vertex;
    geometry_msgs::msg::Point32 previous_vertex;
    geometry_msgs::msg::Point32 next_vertex;
    for(int index_vertex=0; index_vertex<number_vertices; index_vertex++){
      vertex          = index_point_vector_with_wrap_around(original_polygon.points, index_vertex);
      previous_vertex = index_point_vector_with_wrap_around(original_polygon.points, index_vertex - 1);
      next_vertex     = index_point_vector_with_wrap_around(original_polygon.points, index_vertex + 1);
      geometry_msgs::msg::Vector3 vector_previous_to_this_vertex = iic::get_normed_vector_from_point_to_point(previous_vertex, vertex);
      geometry_msgs::msg::Vector3 vector_next_to_this_vertex = iic::get_normed_vector_from_point_to_point(next_vertex, vertex);
      double scalar_product = vector_previous_to_this_vertex.x * vector_next_to_this_vertex.x + vector_previous_to_this_vertex.y * vector_next_to_this_vertex.y;
      double pi = 3.14159265359;
      double shifting_distance = distance_to_shift_edges / cos(pi/2.0 - acos(scalar_product));
      geometry_msgs::msg::Point32 shifted_vertex;
      shifted_vertex.x = vertex.x + shifting_distance * vector_previous_to_this_vertex.x + shifting_distance * vector_next_to_this_vertex.x;
      shifted_vertex.y = vertex.y + shifting_distance * vector_previous_to_this_vertex.y + shifting_distance * vector_next_to_this_vertex.y;
      bool error = !std::isfinite(shifted_vertex.x) || !std::isfinite(shifted_vertex.y);
      if(error){
        RCLCPP_ERROR(logger, "problem with %f %f \n\
          at index %i out of %i \n\
          vertex: %f %f \n\
          previous_vertex: %f %f \n\
          next_vertex: %f %f \n\
          vector_previous_to_this_vertex: %f %f \n\
          vector_next_to_this_vertex: %f %f \n\
          scalar_product: %f \n Vertices:",
          shifted_vertex.x, shifted_vertex.y,
          index_vertex, number_vertices,
          vertex.x, vertex.y,
          previous_vertex.x, previous_vertex.y,
          next_vertex.x, next_vertex.y,
          vector_previous_to_this_vertex.x, vector_previous_to_this_vertex.y,
          vector_next_to_this_vertex.x, vector_next_to_this_vertex.y,
          scalar_product);
        for(auto vertex : original_polygon.points)
          RCLCPP_ERROR(logger, "vertex: x: %f   y: %f", vertex.x, vertex.y);
        continue;
      }
      expanded_obstacle.polygon.points.push_back(shifted_vertex);
    }
    expanded_obstacles.obstacles.push_back(expanded_obstacle);
  }
  return expanded_obstacles;
}


void PurePursuitIIC::expressAllObstaclesAsPolygons(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, double minimum_distance_between_vertices) const {
  for(auto &obst : obstacles.obstacles){
    // typically costmap_converter repeats the first point at the end. I don't want that
    while(obst.polygon.points.size() > 1 && iic::euclidean_distance(obst.polygon.points.back(), obst.polygon.points[0]) < 0.5*minimum_distance_between_vertices)
      obst.polygon.points.pop_back();
    if(obst.polygon.points.size() == 1){ // Circle or Point (replaced by square)
      double square_side_length = std::max(2.0*obst.radius, minimum_distance_between_vertices);
      auto center = obst.polygon.points[0];
      costmap_converter_msgs::msg::ObstacleMsg new_obst;
      new_obst.header = obst.header;
      geometry_msgs::msg::Point32 a;
      a.x = center.x + square_side_length/2.0;
      a.y = center.y + square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      a.x = center.x - square_side_length/2.0;
      a.y = center.y + square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      a.x = center.x - square_side_length/2.0;
      a.y = center.y - square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      a.x = center.x + square_side_length/2.0;
      a.y = center.y - square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      obst = new_obst;
    }else if(obst.polygon.points.size() == 2){ // Line
      auto a = obst.polygon.points[0];
      auto b = obst.polygon.points[1];
      geometry_msgs::msg::Vector3 a_to_b = iic::get_normed_vector_from_point_to_point(a, b);
      geometry_msgs::msg::Vector3 orthogonal_to_a_to_b;
      orthogonal_to_a_to_b.x = a_to_b.y;
      orthogonal_to_a_to_b.y = -a_to_b.x; // with this definition, it is always the original vector rotated clockwise by 90°
      geometry_msgs::msg::Point32 a1;
      a1.x = a.x - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      a1.y = a.y - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      geometry_msgs::msg::Point32 a2;
      a2.x = a.x + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      a2.y = a.y + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      geometry_msgs::msg::Point32 b1;
      b1.x = b.x - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      b1.y = b.y - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      geometry_msgs::msg::Point32 b2;
      b2.x = b.x + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      b2.y = b.y + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      costmap_converter_msgs::msg::ObstacleMsg new_obst;
      new_obst.header = obst.header;
      new_obst.polygon.points.push_back(a1);
      new_obst.polygon.points.push_back(a2);
      new_obst.polygon.points.push_back(b2);
      new_obst.polygon.points.push_back(b1);
      obst = new_obst;
    }
    //TODO: check if all points of polygons are given in counterclockwise order. (e.g. by creating the halfspace based on first 2 points and checking whether the third is within.)
  }
}


void PurePursuitIIC::removeSmallAnglesInPolygons(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, double minimum_distance_between_vertices, double min_angle) const {
  for(auto &obst : obstacles.obstacles){
    costmap_converter_msgs::msg::ObstacleMsg new_obst;
    new_obst.header = obst.header;
    int number_vertices = obst.polygon.points.size();
    geometry_msgs::msg::Point32 vertex;
    geometry_msgs::msg::Point32 previous_vertex;
    geometry_msgs::msg::Point32 next_vertex;
    for(int index_vertex=0; index_vertex<number_vertices; index_vertex++){
      vertex          = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex);
      previous_vertex = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex - 1);
      next_vertex     = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex + 1);
      geometry_msgs::msg::Vector3 vec_to_previous_vertex = iic::get_normed_vector_from_point_to_point(vertex, previous_vertex);
      geometry_msgs::msg::Vector3 vec_to_next_vertex = iic::get_normed_vector_from_point_to_point(vertex, next_vertex);
      double scalar_product = vec_to_previous_vertex.x * vec_to_next_vertex.x + vec_to_previous_vertex.y * vec_to_next_vertex.y;
      double angle = std::acos(scalar_product);
      if(angle < min_angle){
        auto auxiliary_point = vertex;
        auxiliary_point.x += vec_to_previous_vertex.x + vec_to_next_vertex.x;
        auxiliary_point.y += vec_to_previous_vertex.y + vec_to_next_vertex.y;
        geometry_msgs::msg::Vector3 vec_to_auxiliary_point = iic::get_normed_vector_from_point_to_point(vertex, auxiliary_point);
        geometry_msgs::msg::Vector3 orthogonal_vec;
        orthogonal_vec.x = vec_to_auxiliary_point.y;
        orthogonal_vec.y = -vec_to_auxiliary_point.x; // with this definition, it is always the original vector rotated clockwise by 90°
        geometry_msgs::msg::Point32 new_vertex_1 = vertex;
        geometry_msgs::msg::Point32 new_vertex_2 = vertex;
        new_vertex_1.x -= (minimum_distance_between_vertices/2.0) * orthogonal_vec.x;
        new_vertex_1.y -= (minimum_distance_between_vertices/2.0) * orthogonal_vec.y;
        new_vertex_2.x += (minimum_distance_between_vertices/2.0) * orthogonal_vec.x;
        new_vertex_2.y += (minimum_distance_between_vertices/2.0) * orthogonal_vec.y;
        new_obst.polygon.points.push_back(new_vertex_1);
        new_obst.polygon.points.push_back(new_vertex_2);
      }else{
        new_obst.polygon.points.push_back(vertex);
      }
    }
    obst = new_obst;
  }
}


void PurePursuitIIC::sort_obstacles_by_distance(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, const geometry_msgs::msg::PoseStamped pose_in_map) const {
  // atribute `radius` is not needed any more. Temporarily store smallest distance in there for sorting
  for(auto &obst : obstacles.obstacles)
    obst.radius = shortest_distance(obst, pose_in_map);
  std::sort(obstacles.obstacles.begin(), obstacles.obstacles.end(), [](costmap_converter_msgs::msg::ObstacleMsg obst_1, costmap_converter_msgs::msg::ObstacleMsg obst_2){return obst_1.radius < obst_2.radius;});
  for(auto &obst : obstacles.obstacles)
    obst.radius = 0.0;
}


double PurePursuitIIC::shortest_distance(const costmap_converter_msgs::msg::ObstacleMsg &obstacle, const geometry_msgs::msg::PoseStamped &pose_in_map) const {
  double smallest_dist = iic::euclidean_distance(obstacle.polygon.points[0], pose_in_map.pose.position);
  for(auto &vertex : obstacle.polygon.points)
    smallest_dist = std::min(smallest_dist, iic::euclidean_distance(vertex, pose_in_map.pose.position));
  return smallest_dist;
}


casadi::DM PurePursuitIIC::get_obstacles_inequality_matrix(const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, casadi::DM &obstacles_are_on, casadi::DM &edges_are_on) const{
  //assuming that the vertecex are given in counterlockwise order
  casadi::DM obstacles_inequality_matrix = casadi::DM::zeros(0, 3);
  int number_considered_obst = std::min<int>(this->max_number_obstacles, obstacles.obstacles.size());
  for(int index_obst=0; index_obst<number_considered_obst; index_obst++){
    const auto &obst = obstacles.obstacles[index_obst];
    obstacles_are_on(index_obst) = 1.0;
    casadi::DM A = casadi::DM::zeros(this->max_number_verteces_per_obstacles, 2); // some of the last may stay unused, but the dimension has to be always as defined in the MPC problem
    casadi::DM b = casadi::DM::zeros(this->max_number_verteces_per_obstacles, 1);
    int number_considered_verteces = std::min<int>(this->max_number_verteces_per_obstacles, obst.polygon.points.size());
    for(int index_vertex=0; index_vertex<number_considered_verteces; index_vertex++){
      edges_are_on(index_obst, index_vertex) = 1.0;
      auto vertex          = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex);
      auto next_vertex     = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex + 1);
      double dx = next_vertex.x - vertex.x;
      double dy = next_vertex.y - vertex.y;
      A(index_vertex, 0) = dy;
      A(index_vertex, 1) = -dx;
      b(index_vertex, 0) = vertex.x * dy - vertex.y * dx;
      // the line from vertex to next_vertex is the border of the halfspace {p element R^2 | b - a * p > 0}, where a and b are the rows of the variables A and b. If these conditions for all the rows are fulfilled, p is in the obstacle/polygon.
    }
    auto A_and_b = casadi::DM::horzcat({A, b});
    obstacles_inequality_matrix = casadi::DM::vertcat({obstacles_inequality_matrix, A_and_b});
  }
  // fill up the matrix to have the right dimension
  int number_unused_obstacle_constraints = this->max_number_obstacles - obstacles.obstacles.size();
  if(number_unused_obstacle_constraints > 0){
    casadi::DM zeros_to_correct_dimesion = casadi::DM::zeros(number_unused_obstacle_constraints*this->max_number_verteces_per_obstacles, 3);
    obstacles_inequality_matrix = casadi::DM::vertcat({obstacles_inequality_matrix, zeros_to_correct_dimesion});
  }
  return obstacles_inequality_matrix;
}


void PurePursuitIIC::norm_obstacles_inequality_matrix(casadi::DM &obstacles_inequality_matrix, const casadi::DM &edges_are_on) const{
  for(int index_obst=0; index_obst<this->max_number_obstacles; index_obst++){
    for(int index_edge=0; index_edge<this->max_number_verteces_per_obstacles; index_edge++){
      int index_row = index_obst*this->max_number_verteces_per_obstacles + index_edge;
      bool edge_is_on = (double)edges_are_on(index_obst, index_edge) > 0.5;
      if(edge_is_on){
        double a1 = (double)obstacles_inequality_matrix(index_row, 0);
        double a2 = (double)obstacles_inequality_matrix(index_row, 1);
        double a_abs = sqrt(pow(a1,2)+pow(a2,2));
        for(int index_col=0; index_col<3; index_col++)
          obstacles_inequality_matrix(index_row, index_col) = obstacles_inequality_matrix(index_row, index_col) / a_abs;
      }
    }
  }
}


geometry_msgs::msg::Point32 PurePursuitIIC::index_point_vector_with_wrap_around(const std::vector<geometry_msgs::msg::Point32> &point_vec, int index) const{
  while(index < 0)
    index += point_vec.size();
  while(index >= point_vec.size())
    index -= point_vec.size();
  return point_vec[index];
}


void PurePursuitIIC::add_test_polygon(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const{
  costmap_converter_msgs::msg::ObstacleMsg test_obstacle;
  test_obstacle.header.frame_id = "map";
  test_obstacle.header.stamp = this->node.lock()->get_clock()->now();
  geometry_msgs::msg::Point32 p1;
  p1.x = -4.0;
  p1.y = -2.0;
  test_obstacle.polygon.points.push_back(p1);
  geometry_msgs::msg::Point32 p2;
  p2.x = -2.0;
  p2.y = 5.0;
  test_obstacle.polygon.points.push_back(p2);
  geometry_msgs::msg::Point32 p3;
  p3.x = -7.0;
  p3.y = 4.0;
  test_obstacle.polygon.points.push_back(p3);
  obstacles.obstacles.push_back(test_obstacle);
}


} // namespace nav2_iic

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(nav2_iic::PurePursuitIIC, nav2_core::Controller)
