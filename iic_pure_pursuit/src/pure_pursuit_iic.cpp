/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 *  Author(s): Shrijit Singh <shrijitsingh99@gmail.com>
 *
 */

#define _USE_MATH_DEFINES 
/* 
pre-processor directives -> tells to load this code (using MACRO) before compilation
allows initialize/set VARIABLE values: 
  #define MAX_VALUE 100 
and Functions : 
  #define findSq(x) (x * x)
*/ 
                          

#include <algorithm>      // C++ libs for algos and fucntions
#include <string>
#include <memory>         // needed for smart pointers

#include <math.h> 
#include <casadi/casadi.hpp>
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_iic_interfaces/srv/give_waypoints_to_mpc.hpp"
#include <Eigen/Dense>
#include <cstdlib>
#include <sstream>
/* 
maybe switch to <cmath> according to:https://cplusplus.com/forum/general/102410/. 
AFAIK .h is for C and not C++ counterpart (https://stackoverflow.com/questions/4404725/why-do-some-includes-need-the-h-and-others-not)
*/

#include <chrono>
using namespace std::chrono_literals; // is like `from chrono import s, h` used:LINE 101  


#include "var_predictor_interfaces/msg/path_with_cov_array.hpp" /* this would (/will) be needed, if I decide to first subscribe here to the 
                                                                  predictions and pass it to the mpc_calculation_node.py by the service request.
                                                                */
#include "nav2_iic_interfaces/srv/mpc_calculation.hpp"
#include "std_msgs/msg/float64.hpp"

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "iic_pure_pursuit/pure_pursuit_iic.hpp" 
/**
  * points to the @class PurePursuitIIC defined in the @file pure_pursuit_iic.hpp 
  * 
  * @brief: it provides Only fucntion (method) prototypes in the .hpp  that is used by .cpp class when the method is invoked using `ClassName::MethodName`
  * and Class Variables. It Inherits from the Base @class nav2_core::Controller.
  * This class also has child class specific methods 
  *  - to extract pose from Global plan, and
  * - set speed limits
  *
  * Check out the @file pure_pursuit_iic.hpp at this point to figure out its functionality
  
*/
#include "nav2_util/geometry_utils.hpp"

// using namespace std;  // @todo: answer-> why not use this?  
using std::hypot; // to do sqrt of sum of sqrs without overflowing (intermediate value:infinity) and underflow (intermediate value:zero)
using std::min;   // is like `from algorithm.stl_algo import min, max` 
using std::max;
using std::abs;
using nav2_util::declare_parameter_if_not_declared; // is like `from nav2_util/node_utils import declare_parameter_if_not_declared` 
using nav2_util::geometry_utils::euclidean_distance;
using std::placeholders::_1;
using std::placeholders::_2;

// casting of DM-matrix: https://github.com/casadi/casadi/issues/2563

void DM2MatrixXd(casadi::DM& in, Eigen::MatrixXd& out, int numRows, int numCol) {
	out.resize(numRows, numCol);
	std::vector<double> inVec = static_cast<std::vector<double>>(in);
	std::copy(inVec.data(), inVec.data() + inVec.size(), out.data());
	if(((int)inVec.size()) != numRows * numCol) std::cout << "Error in DM2MatrixXd: not matching dimensions" << std::endl;
	return;
}

casadi::DM MatrixXd2DM(Eigen::MatrixXd& in, int numRows, int numCol) {
	casadi::DM myDM(casadi::Sparsity::dense(numRows,numCol));
	std::copy(in.data(), in.data() + in.size(), myDM.ptr());
	return myDM;
}

casadi::DM Vector2DM(std::vector<double>& in, int numRows, int numCol) { // numRows or numCol should be 1 (depending whether the output is a row or column vector)
	casadi::DM myDM(casadi::Sparsity::dense(numRows,numCol));
	std::copy(in.data(), in.data() + in.size(), myDM.ptr());
	return myDM;
}

std::string num_2_str(double num){
    std::ostringstream oss;
    oss << num;
    return oss.str();
}


namespace nav2_iic // grouping under `namespace`; just like chrono_literals to faiciltate namespace std::chrono_literals
{

  // Fucntion (Nethod) Implementation
  void PurePursuitIIC::configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
  {
    node_ = parent; // is a reference to parent lifecycle node (a weak ptr) in @class PurePursuitIIC varaible (also a weak ptr) 

    auto node = node_.lock(); // `auto` specifies the type of variable at run time
                              // `.lock()` converts weak ptr to shared 

    costmap_ros_ = costmap_ros;  // Assigning the Class varaibles a value
    tf_ = tf;                    // tf and costmap_ros are parameters passed into the class variable (with a trailing _)
    plugin_name_ = name;
    logger_ = node->get_logger(); //its calling the logger method from the parent LCnode or class in .hpp file 
    clock_ = node->get_clock();   // -> is used to access through a pointer, instead it would be node.get_logger 

    // general parameters
    declare_parameter_if_not_declared(node, "controller_frequency", rclcpp::ParameterValue(2.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".transform_tolerance", rclcpp::ParameterValue(0.1));
    declare_parameter_if_not_declared(node, plugin_name_ + ".length_prediction_horizon", rclcpp::ParameterValue(15));
    declare_parameter_if_not_declared(node, plugin_name_ + ".use_rk4", rclcpp::ParameterValue(true));
    declare_parameter_if_not_declared(node, plugin_name_ + ".use_max_cpu_time", rclcpp::ParameterValue(true));
    declare_parameter_if_not_declared(node, plugin_name_ + ".compensate_computation_time", rclcpp::ParameterValue(true));
    declare_parameter_if_not_declared(node, plugin_name_ + ".expected_computation_time", rclcpp::ParameterValue(50e-3));
    node->get_parameter("controller_frequency", controller_frequency);
    mpc_cycle_time = 1.0 / controller_frequency;
    double transform_tolerance;
    node->get_parameter(plugin_name_ + ".transform_tolerance", transform_tolerance);
    transform_tolerance_ = rclcpp::Duration::from_seconds(transform_tolerance);
    node->get_parameter(plugin_name_ + ".length_prediction_horizon", length_prediction_horizon); // TODO: this is currently a parameter, but it is hardcoded in the python script for generating the mpc problem.
    node->get_parameter(plugin_name_ + ".use_rk4", use_rk4);
    node->get_parameter(plugin_name_ + ".use_max_cpu_time", use_max_cpu_time);
    node->get_parameter(plugin_name_ + ".compensate_computation_time", compensate_computation_time);
    node->get_parameter(plugin_name_ + ".expected_computation_time", expected_computation_time);

  // Parameters, that we give to the casadi-solver
    declare_parameter_if_not_declared(node, plugin_name_ + ".state_const_tolerance", rclcpp::ParameterValue(1.0e-9));
    declare_parameter_if_not_declared(node, plugin_name_ + ".desired_velocity", rclcpp::ParameterValue(0.5));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_linear_velocity", rclcpp::ParameterValue(0.7));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_angular_velocity", rclcpp::ParameterValue(0.3));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_linear_acceleration", rclcpp::ParameterValue(0.7));
    declare_parameter_if_not_declared(node, plugin_name_ + ".max_angular_acceleration", rclcpp::ParameterValue(0.1));
    declare_parameter_if_not_declared(node, plugin_name_ + ".w_pos", rclcpp::ParameterValue(100.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".w_lin_vel", rclcpp::ParameterValue(10.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".w_lin_acc", rclcpp::ParameterValue(1.0e+4));
    declare_parameter_if_not_declared(node, plugin_name_ + ".w_ang_acc", rclcpp::ParameterValue(500.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".w_radius", rclcpp::ParameterValue(0.0));
    declare_parameter_if_not_declared(node, plugin_name_ + ".w_avoid_getting_stuck", rclcpp::ParameterValue(10.0));
    node->get_parameter(plugin_name_ + ".state_const_tolerance", state_const_tolerance);
    node->get_parameter(plugin_name_ + ".desired_velocity", desired_velocity);
    node->get_parameter(plugin_name_ + ".max_linear_velocity", max_linear_velocity);
    node->get_parameter(plugin_name_ + ".max_angular_velocity", max_angular_velocity);
    node->get_parameter(plugin_name_ + ".max_linear_acceleration", max_linear_acceleration);
    node->get_parameter(plugin_name_ + ".max_angular_acceleration", max_angular_acceleration);
    node->get_parameter(plugin_name_ + ".w_pos", w_pos);
    node->get_parameter(plugin_name_ + ".w_lin_vel", w_lin_vel);
    node->get_parameter(plugin_name_ + ".w_lin_acc", w_lin_acc);
    node->get_parameter(plugin_name_ + ".w_ang_acc", w_ang_acc);
    node->get_parameter(plugin_name_ + ".w_radius", w_radius);
    node->get_parameter(plugin_name_ + ".w_avoid_getting_stuck", w_avoid_getting_stuck);
    // ros2_params = casadi::DM::zeros(13);
    // ros2_params(0)  = mpc_cycle_time;
    // ros2_params(1)  = state_const_tolerance;
    // ros2_params(2)  = desired_velocity;
    // ros2_params(3)  = max_linear_velocity;
    // ros2_params(4)  = max_angular_velocity;
    // ros2_params(5)  = max_linear_acceleration;
    // ros2_params(6)  = max_angular_acceleration;
    // ros2_params(7)  = w_pos;
    // ros2_params(8)  = w_lin_vel;
    // ros2_params(9)  = w_lin_acc;
    // ros2_params(10) = w_ang_acc;
    // ros2_params(11) = w_radius;
    // ros2_params(12) = w_avoid_getting_stuck;

    // TODO: make maximum velocity (scalar) and reference velocity (vector with dimension N+1) cadadi-parameters. I want to set the max at runtime. Furthermore the reference should not be larger than max and become 0 for where we reach the goal pose.

    // is it possible, that the current planner only plans until the next waypoint. In my thesis, the global plan continued through all waypoints.


		//generate and read file that includes the definition of the optimization problem
    std::string iic_pure_pursuit_share = ament_index_cpp::get_package_share_directory("iic_pure_pursuit");
    std::string python_script_path = iic_pure_pursuit_share + "/../../lib/iic_pure_pursuit/create_mpc_problem.py";
    std::string python_args = "";
    python_args += " --mpc_cycle_time " + num_2_str(mpc_cycle_time);
    if(use_rk4)
        python_args += " --use_rk4";
    if(use_max_cpu_time)
        python_args += " --use_max_cpu_time";
    python_args += " --length_prediction_horizon " + num_2_str(length_prediction_horizon);
    python_args += " --state_const_tolerance " + num_2_str(state_const_tolerance);
    python_args += " --desired_velocity " + num_2_str(desired_velocity);
    python_args += " --max_linear_velocity " + num_2_str(max_linear_velocity);
    python_args += " --max_angular_velocity " + num_2_str(max_angular_velocity);
    python_args += " --max_linear_acceleration " + num_2_str(max_linear_acceleration);
    python_args += " --max_angular_acceleration " + num_2_str(max_angular_acceleration);
    python_args += " --w_pos " + num_2_str(w_pos);
    python_args += " --w_lin_vel " + num_2_str(w_lin_vel);
    python_args += " --w_lin_acc " + num_2_str(w_lin_acc);
    python_args += " --w_ang_acc " + num_2_str(w_ang_acc);
    python_args += " --w_radius " + num_2_str(w_radius);
    python_args += " --w_avoid_getting_stuck " + num_2_str(w_avoid_getting_stuck);
    int returnCode = system(("python3 "+python_script_path+python_args).c_str());
    if (returnCode != 0)
        RCLCPP_FATAL(logger_, "Something went wrong while calling the Python script to generate the mpc problem using casadi.");
		casadi::SX a = casadi::SX::sym("a");
		casadi::Function loadFunc("loadFunc", {a}, {10*a}); //an arbitrary function just for loading another function
		mpcSolver_ = loadFunc.load(iic_pure_pursuit_share+"/mpc_problem.casadi");
		mpcSolver_old_ = loadFunc.load(iic_pure_pursuit_share+"/config/mpc_problem_original.casadi"); // TODO: only for debugging



    // Creating Publishers and Service

    global_pub_ = node->create_publisher<nav_msgs::msg::Path>("received_global_plan", 1);
    relevant_poses_of_global_plan_pub_ = node->create_publisher<nav_msgs::msg::Path>("relevant_poses_of_global_plan", 1);
    computation_time_pub_ = node->create_publisher<std_msgs::msg::Float64>("computation_time", 1);
    // give_waypoints_to_mpc_srv = node->create_service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>("give_waypoints_to_mpc", std::bind(&PurePursuitIIC::store_waypoints, this, _1, _2));
    local_path_pub = node->create_publisher<nav_msgs::msg::Path>("local_plan", 10);

    // Creating Service Clients

    mpcCalculationClient = node->create_client<nav2_iic_interfaces::srv::MpcCalculation>("mpc_calculation");
    while (!mpcCalculationClient->wait_for_service(1s))
    {
      if (!rclcpp::ok())
      {
        RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      }
      RCLCPP_INFO(logger_, "service not available, waiting again...");
    }

    // initialize variables
    init_vel_linear = 0.0;
    init_vel_angular = 0.0;
    waypoints = nav_msgs::msg::Path();
    length_prediction_horizon = 15; // TODO: python script has to export this to a yaml, that is read here
    states_ig = casadi::DM::zeros(5, length_prediction_horizon+1);
    control_inputs_ig = casadi::DM::zeros(2, length_prediction_horizon);
  }

  void PurePursuitIIC::cleanup()
  {
    RCLCPP_INFO(
        logger_,
        "Cleaning up controller: %s of type nav2_iic::PurePursuitIIC",
        plugin_name_.c_str());
    global_pub_.reset();
    relevant_poses_of_global_plan_pub_.reset();
    computation_time_pub_.reset();
  }

  void PurePursuitIIC::activate()
  {
    RCLCPP_INFO(
        logger_,
        "Activating controller: %s of type nav2_iic::PurePursuitIIC\"  ",
        plugin_name_.c_str());
    global_pub_->on_activate();
    relevant_poses_of_global_plan_pub_->on_activate();
    computation_time_pub_->on_activate();
  }

  void PurePursuitIIC::deactivate()
  {
    RCLCPP_INFO(
        logger_,
        "Dectivating controller: %s of type nav2_iic::PurePursuitIIC\"  ",
        plugin_name_.c_str());
    global_pub_->on_deactivate();
    relevant_poses_of_global_plan_pub_->on_deactivate();
    computation_time_pub_->on_deactivate();
  }

  geometry_msgs::msg::TwistStamped PurePursuitIIC::computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped &pose,
      const geometry_msgs::msg::Twist & /*twist*/,
      nav2_core::GoalChecker * /*goal_checker*/)
  {
    // pose is in frame odom
    // twist only contains zeros
    // costmap is in frame base_footprint aufgedrückt (therefore for this plugin, the global_plan only needs to be transformed into the frame of the costmap)
    // global_plan_ is in frame map

    std::chrono::steady_clock::time_point begin_cycle = std::chrono::steady_clock::now();

    // transform current pose
    geometry_msgs::msg::PoseStamped poseInMap;
    transformPose(tf_, "map", pose, poseInMap, transform_tolerance_);
    // RCLCPP_INFO(logger_, "poseInMap frame_id: %s", poseInMap.header.frame_id.c_str());

    // get reference poses
    nav_msgs::msg::Path referencePath;
    getReferencePosesFromGlobalPlan(poseInMap, referencePath);






    bool use_python = false;
    bool use_original_mpc_problem = false;
    geometry_msgs::msg::TwistStamped cmd_vel;
    if(use_python){

      // call service, that actually solves the mpc problem
      auto mpc_request = std::make_shared<nav2_iic_interfaces::srv::MpcCalculation::Request>();
      mpc_request->reference_path = referencePath;
      mpc_request->current_pose = poseInMap.pose;
      auto future = mpcCalculationClient->async_send_request(mpc_request);
      future.wait(); // see second answere on https://answers.ros.org/question/343279/ros2-how-to-implement-a-sync-service-client-in-a-node/
      cmd_vel = future.get()->cmd_vel;

    } else{

      // solving MPC problem
      // TODO: increase weight on waypoints
      // TODO: compensate for computation time. Therefore also export casadi-Function for time discrete state space model

      double qz = poseInMap.pose.orientation.z;
      double qw = poseInMap.pose.orientation.w;
      double heading_angle = 0.0;
      if(qz > 0.0)
        heading_angle = 2.0 * acos(qw);
      else
        heading_angle = -2.0 * acos(qw);
      std::vector<casadi::DM> solver_inputs = {};
      std::vector<casadi::DM> solver_outputs = {};
      casadi::DM initial_state = casadi::DM::zeros(5);
      initial_state(0) = poseInMap.pose.position.x;
      initial_state(1) = poseInMap.pose.position.y;
      initial_state(2) = heading_angle;
      initial_state(3) = init_vel_linear;
      initial_state(4) = init_vel_angular;
      casadi::DM reference_points = casadi::DM::ones(2, length_prediction_horizon + 1);
      for(int k=0; k<(length_prediction_horizon+1); k++){
        reference_points(0,k) = referencePath.poses[k].pose.position.x;
        reference_points(1,k) = referencePath.poses[k].pose.position.y;
      }
      casadi::DM w_k = casadi::DM::ones(length_prediction_horizon + 1);
      casadi::DM opt_control_inputs;
      casadi::DM opt_states;
      casadi::DM next_states_ig;
      casadi::DM next_control_inputs_ig;
      if(use_original_mpc_problem){
        solver_inputs = {initial_state, reference_points, states_ig, control_inputs_ig, w_k, casadi::DM::zeros(2, 120)};
        mpcSolver_old_.call(solver_inputs, solver_outputs);
        opt_control_inputs = solver_outputs[0];
        opt_states = solver_outputs[1];
        next_states_ig = solver_outputs[4];
        next_control_inputs_ig = solver_outputs[5];
      }else{
        // solver_inputs = {initial_state, reference_points, states_ig, control_inputs_ig, w_k, ros2_params};
        solver_inputs = {initial_state, reference_points, states_ig, control_inputs_ig, w_k};
        mpcSolver_.call(solver_inputs, solver_outputs);
        opt_control_inputs = solver_outputs[0];
        opt_states = solver_outputs[1]; // TODO: publish these positions as local plan (instead of what currently the python node publishes)
        next_states_ig = solver_outputs[2];
        next_control_inputs_ig = solver_outputs[3];
      }
      double opt_vel_linear_for_k_1  = (double)opt_states(3, 1);
      double opt_vel_angular_for_k_1 = (double)opt_states(4, 1);
      cmd_vel.twist.linear.x = opt_vel_linear_for_k_1;
      cmd_vel.twist.angular.z = opt_vel_angular_for_k_1;

      // prepare for next cycle
      states_ig = next_states_ig;
      control_inputs_ig = next_control_inputs_ig;
      init_vel_linear = opt_vel_linear_for_k_1;
      init_vel_angular = opt_vel_angular_for_k_1;

      nav_msgs::msg::Path local_plan;
      for(int k=0; k<(length_prediction_horizon+1); k++){
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.header.stamp = node_.lock()->get_clock()->now();
        pose.pose.position.x = (double)opt_states(0,k);
        pose.pose.position.y = (double)opt_states(1,k);
        double heading_angle = (double)opt_states(3,k);
        pose.pose.orientation.w = cos(heading_angle/2.0);
        pose.pose.orientation.w = sin(heading_angle/2.0);
        local_plan.poses.push_back(pose);
      }
      local_plan.header.frame_id = "map";
      local_plan.header.stamp = node_.lock()->get_clock()->now();
      local_path_pub->publish(local_plan);
    }









    // output computation time
    std::chrono::steady_clock::time_point end_cycle = std::chrono::steady_clock::now();
    auto computation_time = std::chrono::duration_cast<std::chrono::microseconds>(end_cycle - begin_cycle).count();
    RCLCPP_INFO(logger_, "computation time of whole MPC cycle: %3.1f ms", int(computation_time) * 1e-3);
    std_msgs::msg::Float64 computation_time_msg;
    computation_time_msg.data = int(computation_time) * 1e-6;
    computation_time_pub_->publish(computation_time_msg);

    // wait if computation was faster than expected
    if (compensate_computation_time)
    {
      std::chrono::microseconds expected_computation_time_duration((int)(expected_computation_time / (1e-6)));
      std::this_thread::sleep_until(begin_cycle + expected_computation_time_duration);
      // RCLCPP_INFO(logger_, "cycle time of whole MPC cycle: %3.1f ms", int(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - begin_cycle).count())*1e-3);
    }

    return cmd_vel;
  }

  void PurePursuitIIC::setPlan(const nav_msgs::msg::Path &path)
  {
    global_pub_->publish(path);
    global_plan_ = path;
  }

  void PurePursuitIIC::setSpeedLimit(const double & /*speed_limit*/, const bool & /*percentage*/)
  {
    RCLCPP_INFO(
        logger_,
        "Method setSpeedLimit() is not yet implemented for nav2-controller-plugin of type nav2_iic::PurePursuitIIC");
  }

  void PurePursuitIIC::store_waypoints(const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request::SharedPtr request, const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Response::SharedPtr response)
  {
    waypoints = request->waypoints;
    RCLCPP_INFO(logger_, "Got waypoints!!!");
  }

  void PurePursuitIIC::getReferencePosesFromGlobalPlan(
      const geometry_msgs::msg::PoseStamped &poseInMap,
      nav_msgs::msg::Path &referencePath) const
  {
    // get relevant poses of global_plan_ corresponding to the steps of the prediction horizon, that would lead to the desired_velocity
    int planLength = global_plan_.poses.size();

    // TODO: throw exception (or log error), if global_plan_.header.frame_id != "map"

    // find the closest pose of the global plan to the current pose. This is the reference position for k=0
    int indexClosest = 0;
    double smallestDist = 1e9;
    bool stop = false;
    for (int i = 0; ((i < planLength) & (!stop)); i++)
    {
      double dist = euclidean_distance(global_plan_.poses[i].pose, poseInMap.pose);
      if (dist < smallestDist)
      {
        indexClosest = i;
        smallestDist = dist;
      } else if(dist > 1.5*smallestDist)
      // I can stop the search, if the distance gets larger again.
      stop = true;
  }

  //fill up referencePath with poses, so that the distance between them matches the desired distance
  referencePath.header.frame_id = "map";
  referencePath.poses.push_back(global_plan_.poses[indexClosest]); // reference position for k=0
  double desired_distance = desired_velocity * mpc_cycle_time;
  double path_length = 0.0; // length in meter (not number of entries)
  int k = 1; // already found reference for k=0, so I start at k=1
  for(int i = indexClosest+1; ((i < planLength) & (k <= length_prediction_horizon)); i++){
    path_length += euclidean_distance(global_plan_.poses[i], global_plan_.poses[i-1]);
    if(path_length > k * desired_distance){
      referencePath.poses.push_back(global_plan_.poses[i]);
      k++;
    }
  }
  while(referencePath.poses.size() < (unsigned long int)length_prediction_horizon + 1){ // if global_plan_ is too short, fill up until we have N+1 reference points
    referencePath.poses.push_back(global_plan_.poses[planLength-1]);
  }
  
  relevant_poses_of_global_plan_pub_->publish(referencePath);
}


bool PurePursuitIIC::transformPose(
  const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::string frame,
  const geometry_msgs::msg::PoseStamped & in_pose,
  geometry_msgs::msg::PoseStamped & out_pose,
  const rclcpp::Duration & transform_tolerance
) const
{
  // Implementation taken as is fron nav_2d_utils in nav2_dwb_controller

  if (in_pose.header.frame_id == frame) {
    out_pose = in_pose;
    return true;
  }

  try {
    tf->transform(in_pose, out_pose, frame);
    return true;
  } catch (tf2::ExtrapolationException & ex) {
    auto transform = tf->lookupTransform(
      frame,
      in_pose.header.frame_id,
      tf2::TimePointZero
    );
    if (
      (rclcpp::Time(in_pose.header.stamp) - rclcpp::Time(transform.header.stamp)) >
      transform_tolerance)
    {
      RCLCPP_ERROR(
        rclcpp::get_logger("tf_help"),
        "Transform data too old when converting from %s to %s",
        in_pose.header.frame_id.c_str(),
        frame.c_str()
      );
      RCLCPP_ERROR(
        rclcpp::get_logger("tf_help"),
        "Data time: %ds %uns, Transform time: %ds %uns",
        in_pose.header.stamp.sec,
        in_pose.header.stamp.nanosec,
        transform.header.stamp.sec,
        transform.header.stamp.nanosec
      );
      return false;
    } else {
      tf2::doTransform(in_pose, out_pose, transform);
      return true;
    }
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(
      rclcpp::get_logger("tf_help"),
      "Exception in transformPose: %s",
      ex.what()
    );
    return false;
  }
  return false;
}

} // namespace nav2_iic

// Register this controller as a nav2_core plugin
PLUGINLIB_EXPORT_CLASS(nav2_iic::PurePursuitIIC, nav2_core::Controller)
