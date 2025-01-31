#ifndef PURE_PURSUIT_IIC_HPP_
#define PURE_PURSUIT_IIC_HPP_

// installed libraries
#include <string>
#include <vector>
#include <algorithm>  
#include <memory>  
#include <math.h> 
#include <Eigen/Dense>
#include <cstdlib>
#include <sstream>
#include <chrono>

// git submodule, built from source
#include <casadi/casadi.hpp>

// ROS2 libraries
// standard ROS2 stuff
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_core/exceptions.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
// interfaces, messages ...
#include "std_msgs/msg/float64.hpp"
#include "nav2_iic_interfaces/srv/give_waypoints_to_mpc.hpp"
#include "nav_msgs/msg/path.hpp"
#include "var_predictor_interfaces/msg/path_with_cov_array.hpp" 
#include "nav2_iic_interfaces/srv/mpc_calculation.hpp"
// Controller Specifics
#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_iic
{

class PurePursuitIIC : public nav2_core::Controller
{
public:
  PurePursuitIIC() = default;            // Contructor
  ~PurePursuitIIC() override = default;  // Destructor

  // Only fucntion (method) prototypes in the .hpp  that is used by .cpp class when the method is invoked using `ClassName::MethodName`
  
  // Method 1: Configure : Initializes the controller with specific parameters.
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  // Method 2: Cleanup : Cleans up resources.
  void cleanup() override;

  // Method 3: Activate : Manage the controller's lifecycle states.  
  void activate() override;

  // Method 4: Deactivate : Manage the controller's lifecycle states.
  void deactivate() override;

  // Method 5: ComputeVelocityCommands : Calculates the velocity commands based on current conditions
  geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * /*goal_checker*/) override;

  // Method 6: SetPlan : Sets a path for the controller to follow.
  void setPlan(const nav_msgs::msg::Path & path) override;

  // Method 7: SetSpeedLimit : Sets a speed limit.
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  
  void store_waypoints(const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request::SharedPtr request, const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Response::SharedPtr response);

protected:

  // Method 8: GetReferencePosesFromGlobalPlan : Processes the global plan to extract reference poses.
  void getReferencePosesFromGlobalPlan(const geometry_msgs::msg::PoseStamped & poseInMap, nav_msgs::msg::Path & referencePoses) const; // keyword `const` measn you cannot change the data members inside the function

  // Method 9: TransformPose : Transforms a pose to a specific reference frame.
  bool transformPose(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose, geometry_msgs::msg::PoseStamped & out_pose, const rclcpp::Duration & transform_tolerance) const;

  // Class Variables


  // Syntax: data_type variable_name
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_ {rclcpp::get_logger("PurePursuitIIC")};
  rclcpp::Clock::SharedPtr clock_;

  double desired_linear_vel_;
  double lookahead_dist_;
  double max_angular_vel_;
  rclcpp::Duration transform_tolerance_ {0, 0};

  nav_msgs::msg::Path global_plan_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> global_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> relevant_poses_of_global_plan_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>> computation_time_pub_;

  rclcpp::Client<nav2_iic_interfaces::srv::MpcCalculation>::SharedPtr mpcCalculationClient;
  rclcpp::Service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedPtr give_waypoints_to_mpc_srv;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub;

  double controller_frequency;
  double mpc_cycle_time;
  int length_prediction_horizon;
  bool use_rk4;
  bool use_max_cpu_time;
  bool compensate_computation_time;
  double expected_computation_time;

  double init_vel_linear;
  double init_vel_angular;
  casadi::DM states_ig;
  casadi::DM control_inputs_ig;
  nav_msgs::msg::Path waypoints;

  // Parameters, that we give to the casadi-solver
  // casadi::DM ros2_params;
  double state_const_tolerance;
  double desired_velocity;
  double max_linear_velocity;
  double max_angular_velocity;
  double max_linear_acceleration;
  double max_angular_acceleration;
  double w_pos;
  double w_lin_vel;
  double w_lin_acc;
  double w_ang_acc;
  double w_radius;
  double w_avoid_getting_stuck;
  double w_k_at_waypoints;

  casadi::Function mpcSolver_;
};

}  // namespace nav2_iic

#endif  // PURE_PURSUIT_IIC_HPP_
