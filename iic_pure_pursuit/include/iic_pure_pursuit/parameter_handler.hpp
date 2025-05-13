#ifndef PARAMETER_HANDLER_HPP
#define PARAMETER_HANDLER_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/node_utils.hpp"
#include <nlohmann/json.hpp>
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace iic_pure_pursuit{

class ParameterHandler {
    public:

        ParameterHandler();
        ParameterHandler(rclcpp_lifecycle::LifecycleNode::WeakPtr node_weak_ptr, std::string plugin_name);

        void declare_parameters();
        void load_parameters();

        rclcpp_lifecycle::LifecycleNode::WeakPtr node;
        std::string plugin_name;

        // Parameters:
        double mpc_cycle_time;
        double transform_tolerance;
        int length_prediction_horizon;
        bool use_rk4;  // false is Euler-Method
        bool use_max_cpu_time;
        bool compensate_computation_time;
        double expected_computation_time;
        std::string mpc_file_name;
        std::string kinematic_file_name;
        double state_const_tolerance;
        double desired_velocity;
        double max_linear_velocity;
        double max_angular_velocity;
        double max_linear_acceleration;
        double max_angular_acceleration;
        double w_pos;
        double w_heading;
        double w_lin_vel;
        double w_lin_acc;
        double w_ang_acc;
        double w_radius;
        double w_avoid_getting_stuck;
        double w_slag_static_obstacles;
        double w_k_at_waypoints;
        int max_number_obstacles;
        int max_number_verteces_per_obstacles;
        double sigmoid_scaling_const;
        std::string kinematic_type;

};
} // namespace iic_pure_pursuit

#endif // PARAMETER_HANDLER_HPP