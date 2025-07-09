#include "iic_pure_pursuit/polygon_obstacles.hpp"

namespace iic{


PolygonObstacles::PolygonObstacles(
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_node,
  rclcpp::Logger & logger,
  rclcpp_lifecycle::LifecycleNode::WeakPtr node,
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
  this->logger = &logger;
  this->node = node;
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


void PolygonObstacles::update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame){

  // generating the unprocessed polygons
  this->unprocessed_polygons = *(this->costmap_converter->getObstacles());

  // For debugging only:
  // obstacles.obstacles.clear();
  // add_test_polygon(obstacles);

  // preprocessing of poygons
  // (all is done assuming that the vertices go counterclockwise around the polygon)
  double minimum_distance_between_vertices = this->costmap_converter_node->get_parameter("PolygonDBSMCCH.convex_hull_min_pt_separation").as_double();
  minimum_distance_between_vertices = std::max<double>(minimum_distance_between_vertices, 0.02); // define a minimum even if the parameter is defined as 0.0
  this->processed_polygons = this->unprocessed_polygons;
  express_all_obstacles_as_polygons(minimum_distance_between_vertices);
  remove_small_angles_in_polygon(minimum_distance_between_vertices);
  sort_obstacles_by_distance(pose_in_planning_frame); // for later priotisising the close obstacles, if the number of considered obstacles is limited
  double min_distance_to_polygon = iic::get_conservative_min_distance_to_obstacles(this->costmap_node);
  shift_edges_of_polygons(min_distance_to_polygon);
  calculate_obstacles_inequality_matrix();
  normalize_rows_of_obstacles_inequality_matrix();
}


visualization_msgs::msg::Marker PolygonObstacles::obstacleArrayMsg_to_Marker( // copied from standalone-node of costmap_converter
  const std::string &frame_id,
  const costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const
{
  visualization_msgs::msg::Marker line_list;
  line_list.header.frame_id = frame_id;
  line_list.header.stamp = this->node.lock()->get_clock()->now();
  line_list.ns = "Polygons";
  line_list.action = visualization_msgs::msg::Marker::ADD;
  line_list.pose.orientation.w = 1.0;

  line_list.id = 0;
  line_list.type = visualization_msgs::msg::Marker::LINE_LIST;

  line_list.scale.x = 0.1;
  line_list.color.g = 0.7;
  line_list.color.a = 1.0;

  for (const auto &obstacle : obstacles.obstacles) {
    for (int j = 0; j < (int)obstacle.polygon.points.size() - 1; ++j) {
      geometry_msgs::msg::Point line_start;
      line_start.x = obstacle.polygon.points[j].x;
      line_start.y = obstacle.polygon.points[j].y;
      line_list.points.push_back(line_start);
      geometry_msgs::msg::Point line_end;
      line_end.x = obstacle.polygon.points[j + 1].x;
      line_end.y = obstacle.polygon.points[j + 1].y;
      line_list.points.push_back(line_end);
    }
    // close loop for current polygon
    if (!obstacle.polygon.points.empty() &&
        obstacle.polygon.points.size() != 2) {
      geometry_msgs::msg::Point line_start;
      line_start.x = obstacle.polygon.points.back().x;
      line_start.y = obstacle.polygon.points.back().y;
      line_list.points.push_back(line_start);
      if (line_list.points.size() % 2 != 0) {
        geometry_msgs::msg::Point line_end;
        line_end.x = obstacle.polygon.points.front().x;
        line_end.y = obstacle.polygon.points.front().y;
        line_list.points.push_back(line_end);
      }
    }
  }
  return line_list;
}


visualization_msgs::msg::Marker PolygonObstacles::get_unprocessed_polygons_as_marker() const {
  visualization_msgs::msg::Marker marker = obstacleArrayMsg_to_Marker(this->frame_id, this->unprocessed_polygons);
  return marker;
}


visualization_msgs::msg::Marker PolygonObstacles::get_processed_polygons_as_marker() const {
  visualization_msgs::msg::Marker marker = obstacleArrayMsg_to_Marker(this->frame_id, this->processed_polygons);
  marker.color.r = 1.0;
  marker.color.g = 0.0;
  marker.color.b = 0.0;
  return marker;
}


void PolygonObstacles::express_all_obstacles_as_polygons(double minimum_distance_between_vertices) {
  for(auto &obst : this->processed_polygons.obstacles){
    // typically costmap_converter repeats the first point at the end. I don't want that
    while(obst.polygon.points.size() > 1 && iic::euclidean_distance(obst.polygon.points.back(), obst.polygon.points[0]) < 0.5*minimum_distance_between_vertices)
      obst.polygon.points.pop_back();
    if(obst.polygon.points.size() == 1){ // Circle or Point (replaced by square)
      double square_side_length = std::max(2.0*obst.radius, minimum_distance_between_vertices);
      auto center = obst.polygon.points[0];
      costmap_converter_msgs::msg::ObstacleMsg new_obst;
      new_obst.header = obst.header;
      geometry_msgs::msg::Point32 a;
      a.x = center.x + square_side_length/2.0;
      a.y = center.y + square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      a.x = center.x - square_side_length/2.0;
      a.y = center.y + square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      a.x = center.x - square_side_length/2.0;
      a.y = center.y - square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      a.x = center.x + square_side_length/2.0;
      a.y = center.y - square_side_length/2.0;
      new_obst.polygon.points.push_back(a);
      obst = new_obst;
    }else if(obst.polygon.points.size() == 2){ // Line
      auto a = obst.polygon.points[0];
      auto b = obst.polygon.points[1];
      geometry_msgs::msg::Vector3 a_to_b = iic::get_normed_vector_from_point_to_point(a, b);
      geometry_msgs::msg::Vector3 orthogonal_to_a_to_b;
      orthogonal_to_a_to_b.x = a_to_b.y;
      orthogonal_to_a_to_b.y = -a_to_b.x; // with this definition, it is always the original vector rotated clockwise by 90°
      geometry_msgs::msg::Point32 a1;
      a1.x = a.x - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      a1.y = a.y - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      geometry_msgs::msg::Point32 a2;
      a2.x = a.x + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      a2.y = a.y + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      geometry_msgs::msg::Point32 b1;
      b1.x = b.x - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      b1.y = b.y - (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      geometry_msgs::msg::Point32 b2;
      b2.x = b.x + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.x;
      b2.y = b.y + (minimum_distance_between_vertices/2.0) * orthogonal_to_a_to_b.y;
      costmap_converter_msgs::msg::ObstacleMsg new_obst;
      new_obst.header = obst.header;
      new_obst.polygon.points.push_back(a1);
      new_obst.polygon.points.push_back(a2);
      new_obst.polygon.points.push_back(b2);
      new_obst.polygon.points.push_back(b1);
      obst = new_obst;
    }
    //TODO: check if all points of polygons are given in counterclockwise order. (e.g. by creating the halfspace based on first 2 points and checking whether the third is within.)
  }
}


void PolygonObstacles::remove_small_angles_in_polygon(double minimum_distance_between_vertices) {
  for(auto &obst : this->processed_polygons.obstacles){
    costmap_converter_msgs::msg::ObstacleMsg new_obst;
    new_obst.header = obst.header;
    int number_vertices = obst.polygon.points.size();
    geometry_msgs::msg::Point32 vertex;
    geometry_msgs::msg::Point32 previous_vertex;
    geometry_msgs::msg::Point32 next_vertex;
    for(int index_vertex=0; index_vertex<number_vertices; index_vertex++){
      vertex          = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex);
      previous_vertex = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex - 1);
      next_vertex     = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex + 1);
      geometry_msgs::msg::Vector3 vec_to_previous_vertex = iic::get_normed_vector_from_point_to_point(vertex, previous_vertex);
      geometry_msgs::msg::Vector3 vec_to_next_vertex = iic::get_normed_vector_from_point_to_point(vertex, next_vertex);
      double scalar_product = vec_to_previous_vertex.x * vec_to_next_vertex.x + vec_to_previous_vertex.y * vec_to_next_vertex.y;
      double angle = std::acos(scalar_product);
      if(angle < this->min_inner_polygon_angle){
        auto auxiliary_point = vertex;
        auxiliary_point.x += vec_to_previous_vertex.x + vec_to_next_vertex.x;
        auxiliary_point.y += vec_to_previous_vertex.y + vec_to_next_vertex.y;
        geometry_msgs::msg::Vector3 vec_to_auxiliary_point = iic::get_normed_vector_from_point_to_point(vertex, auxiliary_point);
        geometry_msgs::msg::Vector3 orthogonal_vec;
        orthogonal_vec.x = vec_to_auxiliary_point.y;
        orthogonal_vec.y = -vec_to_auxiliary_point.x; // with this definition, it is always the original vector rotated clockwise by 90°
        geometry_msgs::msg::Point32 new_vertex_1 = vertex;
        geometry_msgs::msg::Point32 new_vertex_2 = vertex;
        new_vertex_1.x -= (minimum_distance_between_vertices/2.0) * orthogonal_vec.x;
        new_vertex_1.y -= (minimum_distance_between_vertices/2.0) * orthogonal_vec.y;
        new_vertex_2.x += (minimum_distance_between_vertices/2.0) * orthogonal_vec.x;
        new_vertex_2.y += (minimum_distance_between_vertices/2.0) * orthogonal_vec.y;
        new_obst.polygon.points.push_back(new_vertex_1);
        new_obst.polygon.points.push_back(new_vertex_2);
      }else{
        new_obst.polygon.points.push_back(vertex);
      }
    }
    obst = new_obst;
  }
}


void PolygonObstacles::sort_obstacles_by_distance(const geometry_msgs::msg::PoseStamped pose_in_planning_frame){
  // atribute `radius` is not needed any more. Temporarily store smallest distance in there for sorting
  for(auto &obst : this->processed_polygons.obstacles)
    obst.radius = shortest_distance(obst, pose_in_planning_frame);
  std::sort(
    this->processed_polygons.obstacles.begin(),
    this->processed_polygons.obstacles.end(),
    [](costmap_converter_msgs::msg::ObstacleMsg obst_1, costmap_converter_msgs::msg::ObstacleMsg obst_2){return obst_1.radius < obst_2.radius;}
  );
  for(auto &obst : this->processed_polygons.obstacles)
    obst.radius = 0.0;
}


double PolygonObstacles::shortest_distance(const costmap_converter_msgs::msg::ObstacleMsg &obstacle, const geometry_msgs::msg::PoseStamped &pose_in_planning_frame) const {
  double smallest_dist = iic::euclidean_distance(obstacle.polygon.points[0], pose_in_planning_frame.pose.position);
  for(auto &vertex : obstacle.polygon.points)
    smallest_dist = std::min(smallest_dist, iic::euclidean_distance(vertex, pose_in_planning_frame.pose.position));
  return smallest_dist;
}


void PolygonObstacles::shift_edges_of_polygons(double distance_to_shift_edges){
  costmap_converter_msgs::msg::ObstacleArrayMsg expanded_obstacles;
  expanded_obstacles.header = this->processed_polygons.header;
  for(const auto &obst : this->processed_polygons.obstacles){
    auto original_polygon = obst.polygon;
    int number_vertices = original_polygon.points.size();
    if(number_vertices < 3){
      RCLCPP_ERROR(*logger, "Got an circle or line (%i points) as an obstacle instead of a polygon. At this point in the code, this shouldn't happen any more", number_vertices);
      continue;
    }
    costmap_converter_msgs::msg::ObstacleMsg expanded_obstacle;
    expanded_obstacle.header = expanded_obstacle.header;
    geometry_msgs::msg::Point32 vertex;
    geometry_msgs::msg::Point32 previous_vertex;
    geometry_msgs::msg::Point32 next_vertex;
    for(int index_vertex=0; index_vertex<number_vertices; index_vertex++){
      vertex          = index_point_vector_with_wrap_around(original_polygon.points, index_vertex);
      previous_vertex = index_point_vector_with_wrap_around(original_polygon.points, index_vertex - 1);
      next_vertex     = index_point_vector_with_wrap_around(original_polygon.points, index_vertex + 1);
      geometry_msgs::msg::Vector3 vector_previous_to_this_vertex = iic::get_normed_vector_from_point_to_point(previous_vertex, vertex);
      geometry_msgs::msg::Vector3 vector_next_to_this_vertex = iic::get_normed_vector_from_point_to_point(next_vertex, vertex);
      double scalar_product = vector_previous_to_this_vertex.x * vector_next_to_this_vertex.x + vector_previous_to_this_vertex.y * vector_next_to_this_vertex.y;
      double pi = 3.14159265359;
      double shifting_distance = distance_to_shift_edges / cos(pi/2.0 - acos(scalar_product));
      geometry_msgs::msg::Point32 shifted_vertex;
      shifted_vertex.x = vertex.x + shifting_distance * vector_previous_to_this_vertex.x + shifting_distance * vector_next_to_this_vertex.x;
      shifted_vertex.y = vertex.y + shifting_distance * vector_previous_to_this_vertex.y + shifting_distance * vector_next_to_this_vertex.y;
      bool error = !std::isfinite(shifted_vertex.x) || !std::isfinite(shifted_vertex.y);
      if(error){
        RCLCPP_ERROR(*logger, "problem with %f %f \n\
          at index %i out of %i \n\
          vertex: %f %f \n\
          previous_vertex: %f %f \n\
          next_vertex: %f %f \n\
          vector_previous_to_this_vertex: %f %f \n\
          vector_next_to_this_vertex: %f %f \n\
          scalar_product: %f \n Vertices:",
          shifted_vertex.x, shifted_vertex.y,
          index_vertex, number_vertices,
          vertex.x, vertex.y,
          previous_vertex.x, previous_vertex.y,
          next_vertex.x, next_vertex.y,
          vector_previous_to_this_vertex.x, vector_previous_to_this_vertex.y,
          vector_next_to_this_vertex.x, vector_next_to_this_vertex.y,
          scalar_product);
        for(auto vertex : original_polygon.points)
          RCLCPP_ERROR(*logger, "vertex: x: %f   y: %f", vertex.x, vertex.y);
        continue;
      }
      expanded_obstacle.polygon.points.push_back(shifted_vertex);
    }
    expanded_obstacles.obstacles.push_back(expanded_obstacle);
  }
  this->processed_polygons = expanded_obstacles;
}


void PolygonObstacles::calculate_obstacles_inequality_matrix(){
  //assuming that the vertecex are given in counterlockwise order
  /* the resulting structure of this->obstacles_inequality_matrix looks like
   * ┌           ┐
   * | A_1   b_1 |
   * | A_2   b_2 |
   * | ...   ... |
   * | A_V   b_V |
   * └           ┘
   * i indicates the number of the obstacle. V = max_number_obstacles
   * A_i is a matrix of size (max_number_verteces_per_obstacles, 2) and b_i is a vector of size (max_number_verteces_per_obstacles, 1).
   * The set { x in R^2 | b_i - A_i * x > 0 } describes the inside on the polygon i. The inequality has to be undestood line by line and all of these lines have to be fulfilled for x being in the polygon.
   * If the actual number of obstacles or the actual number of edges is smaller than the maximum, the remaining rows are filled with zeros.
   * Whether a row of obstacles_inequality_matrix (corresponds to one edge) is used or just filled up with zeros is indicated by `obstacles_are_on(index_obst)` and `edges_are_on(index_obst, index_vertex)`.
   */
  this->obstacles_inequality_matrix = casadi::DM::zeros(0, 3);
  this->obstacles_are_on = casadi::DM::zeros(this->max_number_obstacles);
  this->edges_are_on = casadi::DM::zeros(this->max_number_obstacles, this->max_number_verteces_per_obstacles);
  int number_considered_obst = std::min<int>(this->max_number_obstacles, this->processed_polygons.obstacles.size());
  for(int index_obst=0; index_obst<number_considered_obst; index_obst++){
    const auto &obst = this->processed_polygons.obstacles[index_obst];
    this->obstacles_are_on(index_obst) = 1.0;
    casadi::DM A = casadi::DM::zeros(this->max_number_verteces_per_obstacles, 2); // some of the last may stay unused, but the dimension has to be always as defined in the MPC problem
    casadi::DM b = casadi::DM::zeros(this->max_number_verteces_per_obstacles, 1);
    int number_considered_verteces = std::min<int>(this->max_number_verteces_per_obstacles, obst.polygon.points.size());
    for(int index_vertex=0; index_vertex<number_considered_verteces; index_vertex++){
      this->edges_are_on(index_obst, index_vertex) = 1.0;
      auto vertex          = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex);
      auto next_vertex     = index_point_vector_with_wrap_around(obst.polygon.points, index_vertex + 1);
      double dx = next_vertex.x - vertex.x;
      double dy = next_vertex.y - vertex.y;
      A(index_vertex, 0) = dy;
      A(index_vertex, 1) = -dx;
      b(index_vertex, 0) = vertex.x * dy - vertex.y * dx;
      // the line from vertex to next_vertex is the border of the halfspace {p element R^2 | b - a * p > 0}, where a and b are the rows of the variables A and b. If these conditions for all the rows are fulfilled, p is in the obstacle/polygon.
    }
    auto A_and_b = casadi::DM::horzcat({A, b});
    this->obstacles_inequality_matrix = casadi::DM::vertcat({this->obstacles_inequality_matrix, A_and_b});
  }
  // fill up the matrix to have the right dimension
  int number_unused_obstacle_constraints = this->max_number_obstacles - this->processed_polygons.obstacles.size();
  if(number_unused_obstacle_constraints > 0){
    casadi::DM zeros_to_correct_dimesion = casadi::DM::zeros(number_unused_obstacle_constraints*this->max_number_verteces_per_obstacles, 3);
    this->obstacles_inequality_matrix = casadi::DM::vertcat({this->obstacles_inequality_matrix, zeros_to_correct_dimesion});
  }
}


void PolygonObstacles::normalize_rows_of_obstacles_inequality_matrix(){
  for(int index_obst=0; index_obst<this->max_number_obstacles; index_obst++){
    for(int index_edge=0; index_edge<this->max_number_verteces_per_obstacles; index_edge++){
      int index_row = index_obst*this->max_number_verteces_per_obstacles + index_edge;
      bool edge_is_on = (double)this->edges_are_on(index_obst, index_edge) > 0.5;
      if(edge_is_on){
        double a1 = (double)this->obstacles_inequality_matrix(index_row, 0);
        double a2 = (double)this->obstacles_inequality_matrix(index_row, 1);
        double a_abs = sqrt(pow(a1,2)+pow(a2,2));
        for(int index_col=0; index_col<3; index_col++)
        this->obstacles_inequality_matrix(index_row, index_col) = this->obstacles_inequality_matrix(index_row, index_col) / a_abs;
      }
    }
  }
}


geometry_msgs::msg::Point32 PolygonObstacles::index_point_vector_with_wrap_around(const std::vector<geometry_msgs::msg::Point32> &point_vec, int index) const{
  while(index < 0)
    index += point_vec.size();
  while(index >= point_vec.size())
    index -= point_vec.size();
  return point_vec[index];
}


void PolygonObstacles::add_test_polygon(costmap_converter_msgs::msg::ObstacleArrayMsg &obstacles) const{
  costmap_converter_msgs::msg::ObstacleMsg test_obstacle;
  test_obstacle.header.frame_id = "map";
  test_obstacle.header.stamp = this->node.lock()->get_clock()->now();
  geometry_msgs::msg::Point32 p1;
  p1.x = -4.0;
  p1.y = -2.0;
  test_obstacle.polygon.points.push_back(p1);
  geometry_msgs::msg::Point32 p2;
  p2.x = -2.0;
  p2.y = 5.0;
  test_obstacle.polygon.points.push_back(p2);
  geometry_msgs::msg::Point32 p3;
  p3.x = -7.0;
  p3.y = 4.0;
  test_obstacle.polygon.points.push_back(p3);
  obstacles.obstacles.push_back(test_obstacle);
}





} // namespace iic