#ifndef PURE_PURSUIT_IIC_HPP_
#define PURE_PURSUIT_IIC_HPP_

// installed libraries
#include <string>
#include <vector>
#include <algorithm>  
#include <memory>  
#include <math.h> 
#include <cstdlib>
#include <sstream>
#include <chrono>
#include <cstring>
#include <filesystem>

// git submodule, built from source
#include <casadi/casadi.hpp>

// ROS2 libraries
// standard ROS2 stuff
#include "rclcpp/rclcpp.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_core/exceptions.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"
// interfaces, messages ...
#include "std_msgs/msg/float64.hpp"
#include "nav2_iic_interfaces/srv/give_waypoints_to_mpc.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_iic_interfaces/srv/mpc_calculation.hpp"
#include "visualization_msgs/msg/marker.hpp"
// Controller Specifics
#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"
// Costmap Converter
#include "costmap_converter/costmap_to_polygons.h"

// local headers
//#include "matrix_conversions.hpp"
#include "mpc_problem.hpp"
#include "infinite_improbability_controller.hpp"

namespace nav2_iic{

class PurePursuitIIC : public nav2_core::Controller{
public:
  PurePursuitIIC() = default;
    ~PurePursuitIIC() noexcept override = default;
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name, std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
    void cleanup() override;
    void activate() override;
    void deactivate() override;
    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity, nav2_core::GoalChecker * /*goal_checker*/) override;
    void setPlan(const nav_msgs::msg::Path & path) override;
    void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
    void store_waypoints(const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Request::SharedPtr request, const nav2_iic_interfaces::srv::GiveWaypointsToMpc::Response::SharedPtr response);

protected:

  nav_msgs::msg::Path get_reference_poses_from_global_plan(const geometry_msgs::msg::PoseStamped &pose_in_map, std::vector<bool> &goal_pose_should_be_reached_at_given_step) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::string plugin_name;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros;
  rclcpp::Logger logger {rclcpp::get_logger("PurePursuitIIC")};
  rclcpp::Clock::SharedPtr clock;

  //double desired_linear_vel_;
  //double lookahead_dist_;
  //double max_angular_vel_;
  rclcpp::Duration transform_tolerance {0, 0};

  nav_msgs::msg::Path global_plan;

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> relevant_poses_of_global_plan_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>> computation_time_pub_;

  rclcpp::Service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedPtr give_waypoints_to_mpc_srv;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub;

  double mpc_cycle_time;
  int length_prediction_horizon;
  bool compensate_computation_time;
  double expected_computation_time;

  double vel_linear_at_end_of_computation;
  double vel_angular_at_end_of_computation;
  double currently_applied_acceleration_linear;
  double currently_applied_acceleration_angular;
  casadi::DM states_initial_guess;
  casadi::DM control_inputs_initial_guess;
  nav_msgs::msg::Path waypoints;

  // Parameters, that we give to the casadi-solver
  mpc_problem::MPCParameters mpc_parameters;
  mpc_problem::KinematicInformation kinematic_info;
  double desired_velocity;
  double weight_k_at_waypoints;
  std::string mpc_file_name;
  std::string kinematic_file_name;
  casadi::Function mpcSolver_;
  casadi::Function kinematicModel_;
  int max_number_obstacles;
  int max_number_verteces_per_obstacles;

  // for costmap converter
  rclcpp::Node::SharedPtr intra_proc_node;
  nav2_costmap_2d::Costmap2D* costmap_;
  std::string frame_id_;
  std::shared_ptr<costmap_converter::CostmapToPolygonsDBSMCCH> costmap_converter_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_expanded_obstacles;
  visualization_msgs::msg::Marker obstacleArrayMsg_to_Marker(const std::string &frame_id, const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles);
  costmap_converter_msgs::msg::ObstacleArrayMsg getExpandedObstacles(const costmap_converter_msgs::msg::ObstacleArrayMsg &original_obstacles, double distance_to_shift_edges);
  void expressAllObstaclesAsPolygons(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, double minimum_distance_between_vertices) const;
  void removeSmallAnglesInPolygons(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, double minimum_distance_between_vertices, double min_angle) const;
  void sort_obstacles_by_distance(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, const geometry_msgs::msg::PoseStamped pose_in_map) const;
  double shortest_distance(const costmap_converter_msgs::msg::ObstacleMsg &obstacle, const geometry_msgs::msg::PoseStamped &pose_in_map) const;
  casadi::DM get_obstacles_inequality_matrix(const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, casadi::DM &obstacles_are_on, casadi::DM &edges_are_on) const;
  void norm_obstacles_inequality_matrix(casadi::DM &obstacles_inequality_matrix, const casadi::DM &edges_are_on) const;
  geometry_msgs::msg::Point32 index_point_vector_with_wrap_around(const std::vector<geometry_msgs::msg::Point32> &point_vec, int index) const;
  void add_test_polygon(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const;
};

}  // namespace nav2_iic

#endif  // PURE_PURSUIT_IIC_HPP_
