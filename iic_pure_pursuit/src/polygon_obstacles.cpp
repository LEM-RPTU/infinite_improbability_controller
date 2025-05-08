#include "iic_pure_pursuit/polygon_obstacles.hpp"

namespace iic{


PolygonObstacles::PolygonObstacles(
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_node,
  const double min_inner_polygon_angle,
  const int max_number_obstacles,
  const int max_number_verteces_per_obstacles,
  const std::string node_namespace
  //   const double minimum_distance_between_vertices // taken from costmap_converter_node in every cycle
) :
  min_inner_polygon_angle(min_inner_polygon_angle),
  max_number_obstacles(max_number_obstacles),
  max_number_verteces_per_obstacles(max_number_verteces_per_obstacles)
{
  this->costmap_node = costmap_node;
  std::string odom_topic = "odom"; // TODO: make parameter
  double rate = 5.0; // TODO: make parameter (or multiple of controller frequency)
  this->costmap_converter = std::make_shared<costmap_converter::CostmapToPolygonsDBSMCCH>();
  this->costmap_converter_node.reset(
    new rclcpp::Node("costmap_converter", node_namespace,
    rclcpp::NodeOptions()));
  this->costmap = this->costmap_node->getCostmap();
  this->frame_id = this->costmap_node->getGlobalFrameID();
  costmap_converter->setOdomTopic(odom_topic);
  costmap_converter->initialize(costmap_converter_node);
  costmap_converter->setCostmap2D(this->costmap);
  costmap_converter->startWorker(std::make_shared<rclcpp::Rate>(rate), this->costmap, true);
}




void PolygonObstacles::update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame, const double min_distance_to_polygons){
  // TODO
}

} // namespace iic