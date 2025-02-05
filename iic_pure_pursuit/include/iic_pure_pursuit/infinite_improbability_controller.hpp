#ifndef INFINITE_IMPROBABILITY_CONTROLLER_HPP
#define INFINITE_IMPROBABILITY_CONTROLLER_HPP

#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_util/geometry_utils.hpp>
#include "casadi/casadi.hpp"

void increase_weigths_k_at_waypoints(casadi::DM &weights_k, const double weights_k_at_waypoints,  const int length_prediction_horizon, const double mpc_cycle_time, const nav_msgs::msg::Path waypoints, const nav_msgs::msg::Path referencePoses, const double desired_velocity);

#endif // INFINITE_IMPROBABILITY_CONTROLLER_HPP