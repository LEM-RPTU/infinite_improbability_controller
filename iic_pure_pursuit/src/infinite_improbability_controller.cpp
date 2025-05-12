#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{


double get_heading_angle(geometry_msgs::msg::PoseStamped stamped_pose){
  return get_heading_angle(stamped_pose.pose);
}


double get_heading_angle(geometry_msgs::msg::Pose pose){
  double pi = 3.14159265359; // 355.0 / 113.0;
  double qz = pose.orientation.z;
  double qw = pose.orientation.w;
  double heading_angle = 0.0;
  if(qz > 0.0) {
    heading_angle = 2.0 * acos(qw); // in interval [0, 2pi]
  }
  else {
    heading_angle = -2.0 * acos(qw); // in interval [-2pi, 0]
    heading_angle += 2.0 * pi; // in interval [0, 2pi]
  }
  return heading_angle;
}


/* 
 * This function corrects the heading of the initial guess of states to be within the interval [0, 2pi].
 *
 * From last optimization iteration, states_initial_guess(2, 0) is the heading of the robot at the current time step.
 * which can be outside the interval [0, 2pi]. This function corrects the heading of the initial guess of states
 * to be within the interval [0, 2pi], and then updates all headings in the prediction horizon of initial_guess with the same
 * correction offset.
*/ 
void set_initial_heading_between_zero_and_two_pi(casadi::DM &states_initial_guess, const int lenght_prediction_horizon, const iic::KinematicInformation & kinematic_info){
  double pi = 3.14159265359; // 355.0 / 113.0;
  int heading_index = kinematic_info.state_index.at("heading_angle");
  double heading_k_of_init_guess = (double)states_initial_guess(heading_index, 0);
  double new_heading_k_of_init_guess = std::fmod(heading_k_of_init_guess+2.0*pi, 2.0*pi); // in interval [0, 2pi]
  double correction_offset = new_heading_k_of_init_guess - heading_k_of_init_guess;
  for(int i=0; i<lenght_prediction_horizon+1; i++){
    states_initial_guess(heading_index, i) += correction_offset;
  }
}


void norm_heading_in_state_between_zero_and_two_pi(casadi::DM & state, const iic::KinematicInformation & kinematic_info){
  double pi = 3.14159265359; // 355.0 / 113.0;
  int heading_index = kinematic_info.state_index.at("heading_angle");
  double original_heading = (double)state(heading_index, 0);
  double normed_heading = std::fmod(original_heading+2.0*pi, 2.0*pi); // in interval [0, 2pi]
  state(heading_index, 0) = normed_heading;
}


bool transformPose(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, const geometry_msgs::msg::PoseStamped & in_pose, geometry_msgs::msg::PoseStamped & out_pose, const rclcpp::Duration & transform_tolerance){
  // Implementation taken as is fron nav_2d_utils in nav2_dwb_controller
  if (in_pose.header.frame_id == frame) {
    out_pose = in_pose;
    return true;
  }
  try {
    tf->transform(in_pose, out_pose, frame);
    return true;
  } catch (tf2::ExtrapolationException & ex){
    auto transform = tf->lookupTransform(
      frame,
      in_pose.header.frame_id,
      tf2::TimePointZero
    );
    if ((rclcpp::Time(in_pose.header.stamp) - rclcpp::Time(transform.header.stamp)) > transform_tolerance){
      RCLCPP_ERROR(rclcpp::get_logger("iic"), "Transform data too old when converting from %s to %s", in_pose.header.frame_id.c_str(), frame.c_str());
      RCLCPP_ERROR(rclcpp::get_logger("iic"), "Data time: %ds %uns, Transform time: %ds %uns", in_pose.header.stamp.sec, in_pose.header.stamp.nanosec, transform.header.stamp.sec, transform.header.stamp.nanosec);
      return false;
    }else{
      tf2::doTransform(in_pose, out_pose, transform);
      return true;
    }
  }catch(tf2::TransformException & ex){
    RCLCPP_ERROR(rclcpp::get_logger("iic"), "Exception in transformPose: %s", ex.what());
    return false;
  }
  return false;
}


bool transformPath(const std::shared_ptr<tf2_ros::Buffer> tf, const std::string frame, nav_msgs::msg::Path & in_path, nav_msgs::msg::Path & out_path, const rclcpp::Duration & transform_tolerance){
  out_path.header.frame_id = frame;
  out_path.poses.clear();
  bool success = true;
  for(geometry_msgs::msg::PoseStamped & in_pose : in_path.poses){
    in_pose.header = in_path.header; // the header of individual poses in a path are not filled normally. Only the header of the whole path is used.
    geometry_msgs::msg::PoseStamped out_pose;
    success = success && transformPose(tf, frame, in_pose, out_pose, transform_tolerance);
    out_path.poses.push_back(out_pose);
  }
  if(out_path.poses.size() > 0)
    out_path.header = out_path.poses[0].header;
  return success;
}


// copied from geometry_utils.hpp but now for Point32
/**
 * @brief Get the euclidean distance between 2 geometry_msgs::Point32
 * @param pos1 First point
 * @param pos1 Second point
 * @param is_3d True if a true L2 distance is desired (default false)
 * @return double L2 distance
 */
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point32 & pos2, const bool is_3d){
  double dx = pos1.x - pos2.x;
  double dy = pos1.y - pos2.y;
  if (is_3d) {
    double dz = pos1.z - pos2.z;
    return std::hypot(dx, dy, dz);
  }
  return std::hypot(dx, dy);
}
/**
 * @brief Get the euclidean distance between 2 geometry_msgs::Point32
 * @param pos1 First point
 * @param pos1 Second point
 * @param is_3d True if a true L2 distance is desired (default false)
 * @return double L2 distance
 */
double euclidean_distance(const geometry_msgs::msg::Point32 & pos1, const geometry_msgs::msg::Point & pos2, const bool is_3d){
  double dx = pos1.x - pos2.x;
  double dy = pos1.y - pos2.y;
  if (is_3d) {
    double dz = pos1.z - pos2.z;
    return std::hypot(dx, dy, dz);
  }
  return std::hypot(dx, dy);
}


geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point32 & from_point, const geometry_msgs::msg::Point32 & to_point){
  geometry_msgs::msg::Vector3 vec;
  vec.x = to_point.x - from_point.x;
  vec.y = to_point.y - from_point.y;
  return vec;
}


geometry_msgs::msg::Vector3 get_vector_from_point_to_point(const geometry_msgs::msg::Point & from_point, const geometry_msgs::msg::Point & to_point){
  geometry_msgs::msg::Vector3 vec;
  vec.x = to_point.x - from_point.x;
  vec.y = to_point.y - from_point.y;
  return vec;
}


geometry_msgs::msg::Vector3 get_normed_vector_from_point_to_point(const geometry_msgs::msg::Point32 & start_point, const geometry_msgs::msg::Point32 & end_point){
  geometry_msgs::msg::Vector3 vec;
  double dx = end_point.x - start_point.x;
  double dy = end_point.y - start_point.y;
  double abs = std::hypot(dx, dy);
  vec.x = dx / abs;
  vec.y = dy / abs;
  return vec;
}


double get_angle_of_vector(const geometry_msgs::msg::Vector3 &vector){
  double angle = atan2(vector.y, vector.x);
  if(angle < 0.0)
    angle += 2*M_PI;
  return angle;
}


geometry_msgs::msg::Quaternion heading_angle_to_quaternion(double heading_angle){
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.w = cos(heading_angle / 2.0);
  quaternion.x = 0.0;
  quaternion.y = 0.0;
  quaternion.z = sin(heading_angle / 2.0);
  return quaternion;
}


double get_conservative_min_distance_to_obstacles(std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros){
  if(costmap_ros->getUseRadius()){
    return costmap_ros->getRobotRadius() + costmap_ros->get_parameter("footprint_padding").as_double();
  }else{
    double largest_distance = 0.0;
    auto footprint = costmap_ros->getRobotFootprint();
    for(const auto & point : footprint){
      double distance = std::hypot(point.x, point.y);
      largest_distance = std::max<double>(largest_distance, distance);
    }
    return largest_distance;
  }
}


void simulate_forward(const casadi::DM & current_state, const casadi::DM & control_inputs, casadi::DM & estimated_future_state, double time, casadi::Function discrete_kinematic_model, casadi::DM kinematic_params, int simulation_steps){
  casadi::DM state = current_state;
  casadi::DM time_step(time / simulation_steps);
  for(int i = 0; i < simulation_steps; i++){ // simulate in multiple small steps to increase precision
    std::vector<casadi::DM> kinematic_model_inputs = {state, control_inputs, time_step, kinematic_params};
    std::vector<casadi::DM> kinematic_model_outputs;
    discrete_kinematic_model.call(kinematic_model_inputs, kinematic_model_outputs);
    state = kinematic_model_outputs[0];
  }
  estimated_future_state = state;
  return;
}
void simulate_backwards(const casadi::DM & current_state, const casadi::DM & control_inputs, casadi::DM & estimated_past_state, double time, casadi::Function discrete_kinematic_model, casadi::DM kinematic_params, int simulation_steps){
  simulate_forward(current_state, control_inputs, estimated_past_state, -time, discrete_kinematic_model, kinematic_params, simulation_steps);
}


void adapt_state_according_to_pose(casadi::DM & state, const geometry_msgs::msg::Pose & pose, const iic::KinematicInformation & kinematic_info){
  state(kinematic_info.state_index.at("x")) = pose.position.x;
  state(kinematic_info.state_index.at("y")) = pose.position.y;
  state(kinematic_info.state_index.at("heading_angle")) = iic::get_heading_angle(pose);
}


casadi::DM get_estimated_state_at_end_of_cycle(const casadi::DM & state_at_end_of_last_cycle, const rclcpp::Time & time_at_end_of_last_cycle, const casadi::DM & input_since_last_cycle, const geometry_msgs::msg::PoseStamped & current_pose, const double mpc_cycle_time, const double expected_computation_time, const iic::KinematicInformation & kinematic_info, const casadi::Function & discrete_kinematic_model, const casadi::DM & kinematic_params, const bool compensate_computation_time, std::weak_ptr<rclcpp_lifecycle::LifecycleNode> controller_node){
  casadi::DM initial_state;
  double time_since_end_of_last_cycle = (controller_node.lock()->get_clock()->now() - time_at_end_of_last_cycle).seconds();
  bool is_first_cycle_of_new_motion = time_since_end_of_last_cycle > 2.0*mpc_cycle_time;
  if(is_first_cycle_of_new_motion){
    casadi::DM state_at_end_of_cycle = casadi::DM::zeros(kinematic_info.state_dimension);
    iic::adapt_state_according_to_pose(state_at_end_of_cycle, current_pose.pose, kinematic_info);
    initial_state = state_at_end_of_cycle;
  }else{
    if(compensate_computation_time){
      //simulate forward until the current time point (start of cycle), correct state using feedback (pose) and then simulate to the end of the cycle, which is defined as the discrete time k=0
      casadi::DM state_at_start_of_cycle;
      iic::simulate_forward(state_at_end_of_last_cycle, input_since_last_cycle, state_at_start_of_cycle, time_since_end_of_last_cycle, discrete_kinematic_model, kinematic_params);
      iic::adapt_state_according_to_pose(state_at_start_of_cycle, current_pose.pose, kinematic_info);
      casadi::DM state_at_end_of_cycle;
      iic::simulate_forward(state_at_start_of_cycle, input_since_last_cycle, state_at_end_of_cycle, expected_computation_time, discrete_kinematic_model, kinematic_params);
      initial_state = state_at_end_of_cycle;
    }else{
      iic::simulate_forward(state_at_end_of_last_cycle, input_since_last_cycle, initial_state, mpc_cycle_time, discrete_kinematic_model, kinematic_params);
      iic::adapt_state_according_to_pose(initial_state, current_pose.pose, kinematic_info);
    }
  }
  return initial_state;
}


void adapt_pose_according_to_state(geometry_msgs::msg::Pose & pose, const casadi::DM & state, const iic::KinematicInformation & kinematic_info){
  pose.position.x = static_cast<double>(state(kinematic_info.state_index.at("x")));
  pose.position.y = static_cast<double>(state(kinematic_info.state_index.at("y")));
  pose.orientation = iic::heading_angle_to_quaternion(static_cast<double>(state(kinematic_info.state_index.at("heading_angle"))));
}


casadi::Function load_casadi_function(std::string casadi_file_path){
  casadi::SX a = casadi::SX::sym("a");
  casadi::Function loadFunc("loadFunc", {a}, {10*a}); //an arbitrary function just to load another function
  return loadFunc.load(casadi_file_path);
}


std::string num_2_str(double num){
  std::ostringstream oss;
  oss << num;
  return oss.str();
}


} // namespace iic