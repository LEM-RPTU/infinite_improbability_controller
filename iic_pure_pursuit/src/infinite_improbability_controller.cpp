#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{
/*
 * This function adjusts the cost function weights for reference poses in an MPC (Model Predictive Control) 
 * framework when navigating through multiple waypoints. Instead of aiming for a single goal, this function 
 * deals with multiple sets of poses where:
 * - `waypoints.poses` contains a series of waypoints that define the path.
 * - Each waypoint influences the weights of nearby reference poses to guide the path more accurately through 
 *   these points.
 * 
 * The logic here increases the weight of reference poses that are in close proximity to waypoints, 
 * focusing the MPC's attention on these critical points within the prediction horizon. If a waypoint 
 * lies beyond this horizon, the function will cease further adjustments
 */
void increase_weigths_k_at_waypoints(casadi::DM &weights_k, const double weights_k_at_waypoints, 
                                    const int length_prediction_horizon, 
                                    const double mpc_cycle_time, 
                                    const nav_msgs::msg::Path waypoints, 
                                    const nav_msgs::msg::Path referencePoses, 
                                    const double desired_velocity){
    int search_start = 1;
    for(const geometry_msgs::msg::PoseStamped &pose_stamped : waypoints.poses){
        // Search for the reference pose closest to the current waypoint.
        int index_closest = 0;
        double smallest_distance = nav2_util::geometry_utils::euclidean_distance(pose_stamped.pose, referencePoses.poses[0].pose);
        for(int i=search_start; i<=(length_prediction_horizon+1); i++){
            double distance = nav2_util::geometry_utils::euclidean_distance(pose_stamped.pose, referencePoses.poses[i].pose);
            if(distance < smallest_distance){
                index_closest = i;
                smallest_distance = distance;
            }
        }
        double distance_between_reference_poses = desired_velocity * mpc_cycle_time;
        /* 
         * Check if the waypoint is within the current prediction horizon. 
         * If not, stop modifying weights as this waypoint is too far ahead to influence 
         * current control actions anyway
         */ 
        bool waypoint_is_outside_of_prediction_horizon = smallest_distance > distance_between_reference_poses; 
        if(waypoint_is_outside_of_prediction_horizon){
            break;
        }
        weights_k(index_closest) = weights_k_at_waypoints;
        search_start = index_closest;
    }
}

// solving MPC problem
double get_heading_angle(geometry_msgs::msg::PoseStamped stamped_pose){
  double pi = 3.14159265359; // 355.0 / 113.0;
  double qz = stamped_pose.pose.orientation.z;
  double qw = stamped_pose.pose.orientation.w;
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
void set_initial_heading_between_zero_and_two_pi(casadi::DM &states_initial_guess, const int lenght_prediction_horizon){
  double pi = 3.14159265359; // 355.0 / 113.0;
  double heading_k_of_init_guess = (double)states_initial_guess(2, 0);
  double new_heading_k_of_init_guess = std::fmod(heading_k_of_init_guess+2.0*pi, 2.0*pi); // in interval [0, 2pi]
  double correction_offset = new_heading_k_of_init_guess - heading_k_of_init_guess;
  for(int i=0; i<lenght_prediction_horizon+1; i++){
    states_initial_guess(2, i) += correction_offset;
  }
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

geometry_msgs::msg::Vector3 get_normed_vector_from_point_to_point(const geometry_msgs::msg::Point32 & start_point, const geometry_msgs::msg::Point32 & end_point){
  geometry_msgs::msg::Vector3 vec;
  double dx = end_point.x - start_point.x;
  double dy = end_point.y - start_point.y;
  double abs = std::hypot(dx, dy);
  vec.x = dx / abs;
  vec.y = dy / abs;
  return vec;
}

}