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


std::shared_ptr<costmap_converter::CostmapToPolygonsDBSMCCH> costmap_converter;
rclcpp::Node::SharedPtr costmap_converter_node;
nav2_costmap_2d::Costmap2D* costmap;
std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_node;

void update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame, const double min_distance_to_polygons);


};

} // namespace iic

#endif // POLYGON_OBSTACLES_HPP