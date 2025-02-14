#ifndef INFINITE_IMPROBABILITY_CONTROLLER_HPP
#define INFINITE_IMPROBABILITY_CONTROLLER_HPP

#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_util/geometry_utils.hpp>
#include "casadi/casadi.hpp"
#include "tf2_ros/tf2_ros/buffer.h"
namespace iic{
void increase_weigths_k_at_waypoints(casadi::DM &weights_k, const double weights_k_at_waypoints,  const int length_prediction_horizon, const double mpc_cycle_time, const nav_msgs::msg::Path waypoints, const nav_msgs::msg::Path referencePoses, const double desired_velocity);
double get_heading_angle(geometry_msgs::msg::PoseStamped stamped_pose);
void set_initial_heading_between_zero_and_two_pi(casadi::DM &states_initial_guess, const int lenght_prediction_horizon);
bool transformPose(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose, geometry_msgs::msg::PoseStamped & out_pose, const rclcpp::Duration & transform_tolerance);
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point32 & pos2, const bool is_3d = false);
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point & pos2, const bool is_3d = false);
geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point32 & from_point, const geometry_msgs::msg::Point32 & to_point);
geometry_msgs::msg::Vector3 get_normed_vector_from_point_to_point(const geometry_msgs::msg::Point32 & start_point, const geometry_msgs::msg::Point32 & end_point);
} //namespace iic
#endif // INFINITE_IMPROBABILITY_CONTROLLER_HPP