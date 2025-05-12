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
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"
#include "iic_pure_pursuit/mpc_problem.hpp"
#include "iic_pure_pursuit/kinematic_info.hpp"
#include "iic_pure_pursuit/references_to_mpc.hpp"
#include "iic_pure_pursuit/polygon_obstacles.hpp"
#include "iic_pure_pursuit/parameter_handler.hpp"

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

  rclcpp_lifecycle::LifecycleNode::WeakPtr node;
  std::shared_ptr<tf2_ros::Buffer> tf;
  std::string plugin_name;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros;
  rclcpp::Logger logger {rclcpp::get_logger("PurePursuitIIC")};
  rclcpp::Clock::SharedPtr clock;

  rclcpp::Duration transform_tolerance {0, 0};

  nav_msgs::msg::Path global_plan;
  nav_msgs::msg::Path global_plan_in_planning_frame;
  nav_msgs::msg::Path waypoints;
  nav_msgs::msg::Path waypoints_in_planning_frame;
  std::string frame_id_;

  rclcpp::Service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedPtr give_waypoints_to_mpc_srv;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> relevant_poses_of_global_plan_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>> computation_time_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> local_path_pub;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>> unprocessed_obstacles_pub;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::Marker>> expanded_obstacles_pub;

  iic::ReferencesToMPC references {0.0, 0.0, 0};
  std::shared_ptr<iic::PolygonObstacles> polygon_obstacles;
  iic::MPCproblem mpc_problem;

  iic_pure_pursuit::ParameterHandler params;
  iic::KinematicInformation kinematic_info;
  casadi::Function mpcSolver_;
  casadi::Function kinematicModel_;

  struct{
    std::chrono::steady_clock::time_point start_time;
    std::chrono::steady_clock::time_point end_time;
    std_msgs::msg::Float64 duration_msg;
    void start(){
      this->start_time = std::chrono::steady_clock::now();
    };
    void stop(){
      this->end_time = std::chrono::steady_clock::now();
      auto computation_time_in_micro_sec = std::chrono::duration_cast<std::chrono::microseconds>(this->end_time - this->start_time).count();
      duration_msg.data = int(computation_time_in_micro_sec) * 1e-6;
    };
  } computation_time_measurement;
  
  casadi::DM get_initial_state_and_adapt_pose(geometry_msgs::msg::PoseStamped & pose_in_planning_frame);

};

}  // namespace nav2_iic

#endif  // PURE_PURSUIT_IIC_HPP_
