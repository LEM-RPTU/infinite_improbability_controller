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

void update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame);

visualization_msgs::msg::Marker obstacleArrayMsg_to_Marker(const std::string &frame_id, const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const;
visualization_msgs::msg::Marker get_unprocessed_polygons_as_marker() const;
visualization_msgs::msg::Marker get_processed_polygons_as_marker() const;

private:

void express_all_obstacles_as_polygons(double minimum_distance_between_vertices);
void remove_small_angles_in_polygon(double minimum_distance_between_vertices);
void sort_obstacles_by_distance(const geometry_msgs::msg::PoseStamped pose_in_map);
double shortest_distance(const costmap_converter_msgs::msg::ObstacleMsg &obstacle, const geometry_msgs::msg::PoseStamped &pose_in_map) const;
void shift_edges_of_polygons(double distance_to_shift_edges);
void calculate_obstacles_inequality_matrix();
void normalize_rows_of_obstacles_inequality_matrix();
geometry_msgs::msg::Point32 index_point_vector_with_wrap_around(const std::vector<geometry_msgs::msg::Point32> &point_vec, int index) const;
void add_test_polygon(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const;

};

} // namespace iic

#endif // POLYGON_OBSTACLES_HPP