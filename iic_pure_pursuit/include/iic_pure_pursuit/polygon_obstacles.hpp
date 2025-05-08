#ifndef POLYGON_OBSTACLES_HPP
#define POLYGON_OBSTACLES_HPP

#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_util/geometry_utils.hpp>
#include "casadi/casadi.hpp"
#include "tf2_ros/tf2_ros/buffer.h"
#include "nav2_costmap_2d/nav2_costmap_2d/costmap_2d_ros.hpp"
#include "iic_pure_pursuit/mpc_problem.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"
#include "costmap_converter/costmap_to_polygons.h"


namespace iic{

class PolygonObstacles{
public:
PolygonObstacles(
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_node,
  rclcpp::Logger & logger,
  rclcpp_lifecycle::LifecycleNode::WeakPtr node,
  const double min_inner_polygon_angle,
  const int max_number_obstacles,
  const int max_number_verteces_per_obstacles,
  const std::string node_namespace
//   const double minimum_distance_between_vertices // taken from costmap_converter_node in every cycle
);

// settings
const double min_inner_polygon_angle;
const int max_number_obstacles;
const int max_number_verteces_per_obstacles;
std::string frame_id;

// results
casadi::DM obstacles_are_on;
casadi::DM edges_are_on;
casadi::DM obstacles_inequality_matrix;
costmap_converter_msgs::msg::ObstacleArrayMsg unprocessed_polygons;
costmap_converter_msgs::msg::ObstacleArrayMsg processed_polygons;


std::shared_ptr<costmap_converter::CostmapToPolygonsDBSMCCH> costmap_converter;
rclcpp::Node::SharedPtr costmap_converter_node;
nav2_costmap_2d::Costmap2D* costmap;
std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_node;
rclcpp::Logger* logger;
rclcpp_lifecycle::LifecycleNode::WeakPtr node;

void update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame, const double min_distance_to_polygons);

visualization_msgs::msg::Marker obstacleArrayMsg_to_Marker(const std::string &frame_id, const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles);

private:

costmap_converter_msgs::msg::ObstacleArrayMsg getExpandedObstacles(const costmap_converter_msgs::msg::ObstacleArrayMsg &original_obstacles, double distance_to_shift_edges);
void expressAllObstaclesAsPolygons(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, double minimum_distance_between_vertices) const;
void removeSmallAnglesInPolygons(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, double minimum_distance_between_vertices) const;
void sort_obstacles_by_distance(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles, const geometry_msgs::msg::PoseStamped pose_in_map) const;
double shortest_distance(const costmap_converter_msgs::msg::ObstacleMsg &obstacle, const geometry_msgs::msg::PoseStamped &pose_in_map) const;
casadi::DM get_obstacles_inequality_matrix(const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles);
void norm_obstacles_inequality_matrix(casadi::DM &obstacles_inequality_matrix) const;
geometry_msgs::msg::Point32 index_point_vector_with_wrap_around(const std::vector<geometry_msgs::msg::Point32> &point_vec, int index) const;
void add_test_polygon(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const;

};

} // namespace iic

#endif // POLYGON_OBSTACLES_HPP