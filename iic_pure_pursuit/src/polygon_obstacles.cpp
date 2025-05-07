#include "iic_pure_pursuit/polygon_obstacles.hpp"

namespace iic{


PolygonObstacles::PolygonObstacles(
  std::shared_ptr<costmap_converter::CostmapToPolygonsDBSMCCH> costmap_converter,
  rclcpp::Node::SharedPtr costmap_converter_node,
  const double min_inner_polygon_angle,
  const int max_number_obstacles,
  const int max_number_verteces_per_obstacles,
  const std::string frame_id_
  //   const double minimum_distance_between_vertices // taken from costmap_converter_node in every cycle
) :
  costmap_converter(costmap_converter),
  costmap_converter_node(costmap_converter_node),
  min_inner_polygon_angle(min_inner_polygon_angle),
  max_number_obstacles(max_number_obstacles),
  max_number_verteces_per_obstacles(max_number_verteces_per_obstacles),
  frame_id_(frame_id_)
{
  // TODO: copy over initialization
}




void update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame, const double min_distance_to_polygons){
  // TODO
}

} // namespace iic