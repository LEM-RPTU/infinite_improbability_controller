#ifndef PARAMETER_HANDLER_HPP
#define PARAMETER_HANDLER_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/node_utils.hpp"
#include <nlohmann/json.hpp>
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

namespace iic_pure_pursuit{

class ParameterHandler {
  public:

    ParameterHandler();
    ParameterHandler(rclcpp_lifecycle::LifecycleNode::WeakPtr node_weak_ptr, std::string plugin_name, rclcpp::Logger & logger);

    void declare_parameters();
    void load_parameters();

    void declare_kinematic_params(const iic::KinematicInformation &kinematic_info);
    void load_kinematic_params(const iic::KinematicInformation &kinematic_info);

    void declare_and_load_mpc_components_list_and_params(const iic::KinematicInformation &kinematic_info);

    rclcpp_lifecycle::LifecycleNode::WeakPtr node;
    std::string plugin_name;
    rclcpp::Logger* logger;

    // Parameters:
    double mpc_cycle_time;
    double transform_tolerance;
    int length_prediction_horizon;
    bool use_rk4;  // false is Euler-Method
    bool use_max_cpu_time;
    bool compensate_computation_time;
    double expected_computation_time;
    double state_const_tolerance;
    double desired_velocity;
    double w_slag_static_obstacles;
    double w_k_at_waypoints;
    int max_number_obstacles;
    int max_number_verteces_per_obstacles;
    double sigmoid_scaling_const;
    std::string kinematic_type;

    std::map<std::string, double> kinematic_params;

    std::vector<std::string> mpc_components_list;
    std::map<std::string, double> mpc_components_params;

};
} // namespace iic_pure_pursuit

#endif // PARAMETER_HANDLER_HPP