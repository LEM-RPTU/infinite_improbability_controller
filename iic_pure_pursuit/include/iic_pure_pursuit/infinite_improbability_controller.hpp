#ifndef INFINITE_IMPROBABILITY_CONTROLLER_HPP
#define INFINITE_IMPROBABILITY_CONTROLLER_HPP

#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_util/geometry_utils.hpp>
#include "casadi/casadi.hpp"
#include "tf2_ros/tf2_ros/buffer.h"
#include "nav2_costmap_2d/nav2_costmap_2d/costmap_2d_ros.hpp"
#include "iic_pure_pursuit/mpc_problem.hpp"
namespace iic{

/**
 * @brief Extracts reference poses from the global plan for MPC.
 * 
 * The global plan consists of a dense list of poses without time stamps. 
 * This function selects and times these poses based on the current robot position 
 * and a reference velocity to provide time-spaced poses for Model Predictive Control (MPC).
 *
 * @param pose_in_planning_frame The current pose of the robot in the map frame.
 */
nav_msgs::msg::Path get_reference_poses_from_global_plan(
  const geometry_msgs::msg::PoseStamped & pose_in_planning_frame,
  std::vector<bool> & goal_pose_should_be_reached_at_given_step,
  const nav_msgs::msg::Path & global_plan_in_planning_frame,
  const double desired_velocity,
  const double mpc_cycle_time,
  const int length_prediction_horizon
);
// void increase_weigths_k_at_waypoints(casadi::DM &weights_k, const double weights_k_at_waypoints,  const int length_prediction_horizon, const double mpc_cycle_time, const nav_msgs::msg::Path & waypoints, const nav_msgs::msg::Path & referencePoses, const double desired_velocity);
double get_heading_angle(geometry_msgs::msg::PoseStamped stamped_pose);
double get_heading_angle(geometry_msgs::msg::Pose pose);
void set_initial_heading_between_zero_and_two_pi(casadi::DM &states_initial_guess, const int lenght_prediction_horizon);
bool transformPose(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose, geometry_msgs::msg::PoseStamped & out_pose, const rclcpp::Duration & transform_tolerance);
bool transformPath(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, nav_msgs::msg::Path & in_path, nav_msgs::msg::Path & out_path, const rclcpp::Duration & transform_tolerance);
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point32 & pos2, const bool is_3d = false);
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point & pos2, const bool is_3d = false);
geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point32 & from_point, const geometry_msgs::msg::Point32 & to_point);
geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point & from_point, const geometry_msgs::msg::Point & to_point);
geometry_msgs::msg::Vector3 get_normed_vector_from_point_to_point(const geometry_msgs::msg::Point32 & start_point, const geometry_msgs::msg::Point32 & end_point);
casadi::DM get_reference_heading_angles(nav_msgs::msg::Path &referencePoses, const std::vector<bool> &goal_pose_should_be_reached_at_given_step);
double get_angle_of_vector(const geometry_msgs::msg::Vector3 &vector);
geometry_msgs::msg::Quaternion heading_angle_to_quaternion(double heading_angle);
double get_conservative_min_distance_to_obstacles(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros);
void simulate_forward(const casadi::DM & current_state, const casadi::DM & control_inputs, casadi::DM & estimated_future_state, double time, casadi::Function discrete_kinematic_model, casadi::DM kinematic_params, int simulation_steps = 5);
void simulate_backwards(const casadi::DM & current_state, const casadi::DM & control_inputs, casadi::DM & estimated_past_state, double time, casadi::Function discrete_kinematic_model, casadi::DM kinematic_params, int simulation_steps = 5);
void adapt_state_according_to_pose(casadi::DM & state, const geometry_msgs::msg::Pose & pose, const mpc_problem::KinematicInformation & kinematic_info);
casadi::DM get_estimated_state_at_end_of_cycle(const casadi::DM & state_at_end_of_last_cycle, const rclcpp::Time & time_at_end_of_last_cycle, const casadi::DM & input_since_last_cycle, const geometry_msgs::msg::PoseStamped & current_pose, const double mpc_cycle_time, const double expected_computation_time, const mpc_problem::KinematicInformation & kinematic_info, const casadi::Function & discrete_kinematic_model, const casadi::DM & kinematic_params, const bool compensate_computation_time, std::weak_ptr<rclcpp_lifecycle::LifecycleNode> controller_node);

class ReferencesToMPC{
public:
  ReferencesToMPC(
    const geometry_msgs::msg::PoseStamped & pose_in_planning_frame,
    const nav_msgs::msg::Path & global_plan_in_planning_frame,
    const double desired_velocity,
    const double mpc_cycle_time,
    const int length_prediction_horizon
  );
  const double desired_velocity;
  const double mpc_cycle_time;
  const int length_prediction_horizon;
  nav_msgs::msg::Path reference_poses_as_path;
  casadi::DM reference_points;
  casadi::DM reference_heading_angles;
  casadi::DM reference_velocities;
  std::vector<bool> goal_pose_should_be_reached_at_given_step;

 /**
  * @brief Get the time dependent weights object (important for navigate_through_poses)
  * To drive very precisely through the waypoints, the weight for the time steps, when I
  * expect to be at the waypoint, is increased. The corresponding weights for the different
  * time steps are calculated here. The weights are set to 1.0 for all time steps, except for the time steps
  * where I expect to be at the waypoint. For these time steps, the weights are set to weights_k_at_waypoints.
  * 
  * @param waypoints_in_planning_frame waypoints that I should navigate through (if using nav_through_poses) already transformed to the planning frame
  * @param weights_k_at_waypoints factor by how much the weights should be increased at the waypoints
  * @return casadi::DM weights that depend on the discrete time. (as vector of length N+1)
  */
  casadi::DM get_time_dependent_weights(const nav_msgs::msg::Path & waypoints_in_planning_frame, const double weights_k_at_waypoints);
};

} //namespace iic
#endif // INFINITE_IMPROBABILITY_CONTROLLER_HPP