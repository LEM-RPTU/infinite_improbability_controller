/*
 * SPDX-License-Identifier: BSD-3-Clause
 *
 *  Author(s): Shrijit Singh <shrijitsingh99@gmail.com>
 *
 */

#ifndef NAV2_IIC_PLUGIN_HPP_
#define NAV2_IIC_PLUGIN_HPP_

#include <string>
#include <vector>
#include <memory>

#include "var_predictor_interfaces/msg/path_with_cov_array.hpp"
#include "nav2_iic_interfaces/srv/mpc_calculation.hpp"
#include "std_msgs/msg/float64.hpp"

#include "nav2_core/controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_iic_plugin
{

class MpcDynObstaclesController : public nav2_core::Controller
{
public:
  MpcDynObstaclesController() = default;            // Contructor
  ~MpcDynObstaclesController() override = default;  // Destructor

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

protected:

  // Method 8: GetReferencePosesFromGlobalPlan : Processes the global plan to extract reference poses.
  void getReferencePosesFromGlobalPlan(const geometry_msgs::msg::PoseStamped & poseInMap, nav_msgs::msg::Path & referencePath) const; // keyword `const` measn you cannot change the data members inside the function

  // Method 9: TransformPose : Transforms a pose to a specific reference frame.
  bool transformPose(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose, geometry_msgs::msg::PoseStamped & out_pose, const rclcpp::Duration & transform_tolerance) const;

  // Class Variables


  // Syntax: data_type variable_name
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_ {rclcpp::get_logger("MpcDynObstaclesController")};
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

  double controller_frequency;
  double mpcCycleTime;
  int length_prediction_horizon;
  double desired_velocity;
  bool compensate_computation_time;
  double expected_computation_time;
};

}  // namespace nav2_iic_plugin

#endif  // NAV2_IIC_PLUGIN_HPP_
