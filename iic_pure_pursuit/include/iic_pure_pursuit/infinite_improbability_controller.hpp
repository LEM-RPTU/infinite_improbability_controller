#ifndef INFINITE_IMPROBABILITY_CONTROLLER_HPP
#define INFINITE_IMPROBABILITY_CONTROLLER_HPP

#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_util/geometry_utils.hpp>
#include "casadi/casadi.hpp"
#include "tf2_ros/tf2_ros/buffer.h"
#include "nav2_costmap_2d/nav2_costmap_2d/costmap_2d_ros.hpp"
#include "iic_pure_pursuit/kinematic_info.hpp"
namespace iic{
double get_heading_angle(geometry_msgs::msg::PoseStamped stamped_pose);
double get_heading_angle(geometry_msgs::msg::Pose pose);
void set_initial_heading_between_zero_and_two_pi(casadi::DM &states_initial_guess, const int lenght_prediction_horizon, const iic::KinematicInformation & kinematic_info);
void norm_heading_in_state_between_zero_and_two_pi(casadi::DM & state, const iic::KinematicInformation & kinematic_info);
bool transformPose(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose, geometry_msgs::msg::PoseStamped & out_pose, const rclcpp::Duration & transform_tolerance);
bool transformPath(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, nav_msgs::msg::Path & in_path, nav_msgs::msg::Path & out_path, const rclcpp::Duration & transform_tolerance);
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point32 & pos2, const bool is_3d = false);
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point & pos2, const bool is_3d = false);
geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point32 & from_point, const geometry_msgs::msg::Point32 & to_point);
geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point & from_point, const geometry_msgs::msg::Point & to_point);
geometry_msgs::msg::Vector3 get_normed_vector_from_point_to_point(const geometry_msgs::msg::Point32 & start_point, const geometry_msgs::msg::Point32 & end_point);
double get_angle_of_vector(const geometry_msgs::msg::Vector3 &vector);
geometry_msgs::msg::Quaternion heading_angle_to_quaternion(double heading_angle);
double get_conservative_min_distance_to_obstacles(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros);
void simulate_forward(const casadi::DM & current_state, const casadi::DM & control_inputs, casadi::DM & estimated_future_state, double time, casadi::Function discrete_kinematic_model, casadi::DM kinematic_params, int simulation_steps = 5);
void simulate_backwards(const casadi::DM & current_state, const casadi::DM & control_inputs, casadi::DM & estimated_past_state, double time, casadi::Function discrete_kinematic_model, casadi::DM kinematic_params, int simulation_steps = 5);
void adapt_state_according_to_pose(casadi::DM & state, const geometry_msgs::msg::Pose & pose, const iic::KinematicInformation & kinematic_info);
casadi::DM get_estimated_state_at_end_of_cycle(const casadi::DM & state_at_end_of_last_cycle, const rclcpp::Time & time_at_end_of_last_cycle, const casadi::DM & input_since_last_cycle, const geometry_msgs::msg::PoseStamped & current_pose, const double mpc_cycle_time, const double expected_computation_time, const iic::KinematicInformation & kinematic_info, const casadi::Function & discrete_kinematic_model, const casadi::DM & kinematic_params, const bool compensate_computation_time, std::weak_ptr<rclcpp_lifecycle::LifecycleNode> controller_node);
void adapt_pose_according_to_state(geometry_msgs::msg::Pose & pose, const casadi::DM & state, const iic::KinematicInformation & kinematic_info);
casadi::Function load_casadi_function(std::string casadi_file_path);
std::string num_2_str(double num);
} //namespace iic
#endif // INFINITE_IMPROBABILITY_CONTROLLER_HPP