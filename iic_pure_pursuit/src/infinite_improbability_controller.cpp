#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{
  
  
  nav_msgs::msg::Path get_reference_poses_from_global_plan(
    const geometry_msgs::msg::PoseStamped & pose_in_planning_frame,
    std::vector<bool> & goal_pose_should_be_reached_at_given_step,
    const nav_msgs::msg::Path & global_plan_in_planning_frame,
    const double desired_velocity,
    const double mpc_cycle_time,
    const int length_prediction_horizon
  ){
    nav_msgs::msg::Path referencePoses;
    goal_pose_should_be_reached_at_given_step.clear();
    int planLength = global_plan_in_planning_frame.poses.size();
    /** find the closest pose of the global plan to the current pose.
      This is the reference position for k=0
    */  
    int indexClosest = 0;
    double smallestDist = 1e9;
    for (int i = 0; i < planLength; i++){
      double dist = nav2_util::geometry_utils::euclidean_distance(global_plan_in_planning_frame.poses[i].pose, pose_in_planning_frame.pose);
      if (dist < smallestDist){
        indexClosest = i;
        smallestDist = dist;
      }else if(dist > 1.5*smallestDist){
        // I can stop the search, if the distance gets larger again.
        break;
      }else{
        // nothing
      }
    }
    //fill up referencePoses with poses, so that the distance between them matches the desired distance
    referencePoses.header.frame_id = pose_in_planning_frame.header.frame_id;
    referencePoses.poses.push_back(global_plan_in_planning_frame.poses[indexClosest]); // reference position for k=0
    goal_pose_should_be_reached_at_given_step.push_back(false);
    double desired_distance = desired_velocity * mpc_cycle_time;
    double path_length = 0.0; // length in meter (not number of entries)
    int k = 1; // already found reference for k=0, so I start at k=1
    for(int i = indexClosest+1; ((i < planLength) & (k <= length_prediction_horizon)); i++){
      path_length += nav2_util::geometry_utils::euclidean_distance(global_plan_in_planning_frame.poses[i], global_plan_in_planning_frame.poses[i-1]);
      if(path_length > k * desired_distance){
        referencePoses.poses.push_back(global_plan_in_planning_frame.poses[i]);
        goal_pose_should_be_reached_at_given_step.push_back(false);
        k++;
      }else{
        // nothing
      }
    }
    // if global_plan_ is too short, fill up until we have N+1 reference points
    while(referencePoses.poses.size() < (unsigned long int)length_prediction_horizon + 1){ 
      referencePoses.poses.push_back(global_plan_in_planning_frame.poses[planLength-1]);
      goal_pose_should_be_reached_at_given_step.push_back(true);
    }
    return referencePoses;
  }

  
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
// void increase_weigths_k_at_waypoints(casadi::DM &weights_k,
//                                     const double weights_k_at_waypoints, 
//                                     const int length_prediction_horizon, 
//                                     const double mpc_cycle_time, 
//                                     const nav_msgs::msg::Path & waypoints, 
//                                     const nav_msgs::msg::Path & referencePoses, 
//                                     const double desired_velocity){
//     int search_start = 1;
//     for(const geometry_msgs::msg::PoseStamped &pose_stamped : waypoints.poses){
//         // Search for the reference pose closest to the current waypoint.
//         int index_closest = 0;
//         double smallest_distance = nav2_util::geometry_utils::euclidean_distance(pose_stamped.pose, referencePoses.poses[0].pose);
//         for(int i=search_start; i<=(length_prediction_horizon+1); i++){
//             double distance = nav2_util::geometry_utils::euclidean_distance(pose_stamped.pose, referencePoses.poses[i].pose);
//             if(distance < smallest_distance){
//                 index_closest = i;
//                 smallest_distance = distance;
//             }
//         }
//         double distance_between_reference_poses = desired_velocity * mpc_cycle_time;
//         /* 
//          * Check if the waypoint is within the current prediction horizon. 
//          * If not, stop modifying weights as this waypoint is too far ahead to influence 
//          * current control actions anyway
//          */ 
//         bool waypoint_is_outside_of_prediction_horizon = smallest_distance > distance_between_reference_poses; 
//         if(waypoint_is_outside_of_prediction_horizon){
//             break;
//         }
//         weights_k(index_closest) = weights_k_at_waypoints;
//         search_start = index_closest;
//     }
// }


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


casadi::DM get_reference_heading_angles(nav_msgs::msg::Path &referencePoses, const std::vector<bool> &goal_pose_should_be_reached_at_given_step){
  // TODO: Here could be one further exception:
  // If a time step corresponds to a waypoint, maybe we want the orientation of the corresponding waypoint
  casadi::DM reference_heading_angles = casadi::DM::zeros(1, referencePoses.poses.size());
  for(int i=0; i<referencePoses.poses.size(); i++){
    if(goal_pose_should_be_reached_at_given_step[i]){
      // If 'i' corresponds to a point, where we plan to have reached the final goal-pose already, the corresponding referencePose already has a more meaningful orientation. Just keep it!
      reference_heading_angles(0,i) = get_heading_angle(referencePoses.poses[i]);
      continue;
    }
    geometry_msgs::msg::Point previous_point;
    geometry_msgs::msg::Point next_point;
    if((i-1) >= 0)
      previous_point = referencePoses.poses[i-1].pose.position;
    else
      previous_point = referencePoses.poses[0].pose.position;
    if((i+1) <= (referencePoses.poses.size()-1))
      next_point = referencePoses.poses[i+1].pose.position;
    else
      next_point = referencePoses.poses.back().pose.position;
    geometry_msgs::msg::Vector3 direction_vec = get_vector_from_point_to_point(previous_point, next_point);
    double reference_heading_angle = get_angle_of_vector(direction_vec);
    reference_heading_angles(0,i) = reference_heading_angle;
    referencePoses.poses[i].pose.orientation = heading_angle_to_quaternion(reference_heading_angle);
  }
  return reference_heading_angles;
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


void adapt_state_according_to_pose(casadi::DM & state, const geometry_msgs::msg::Pose & pose, const mpc_problem::KinematicInformation & kinematic_info){
  state(kinematic_info.state_index.at("x")) = pose.position.x;
  state(kinematic_info.state_index.at("y")) = pose.position.y;
  state(kinematic_info.state_index.at("heading_angle")) = iic::get_heading_angle(pose);
}


casadi::DM get_estimated_state_at_end_of_cycle(const casadi::DM & state_at_end_of_last_cycle, const rclcpp::Time & time_at_end_of_last_cycle, const casadi::DM & input_since_last_cycle, const geometry_msgs::msg::PoseStamped & current_pose, const double mpc_cycle_time, const double expected_computation_time, const mpc_problem::KinematicInformation & kinematic_info, const casadi::Function & discrete_kinematic_model, const casadi::DM & kinematic_params, const bool compensate_computation_time, std::weak_ptr<rclcpp_lifecycle::LifecycleNode> controller_node){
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


ReferencesToMPC::ReferencesToMPC(
  const geometry_msgs::msg::PoseStamped & pose_in_planning_frame,
  const nav_msgs::msg::Path & global_plan_in_planning_frame,
  const double desired_velocity,
  const double mpc_cycle_time,
  const int length_prediction_horizon
)
: desired_velocity(desired_velocity),
  mpc_cycle_time(mpc_cycle_time),
  length_prediction_horizon(length_prediction_horizon)
{
  this->reference_poses_as_path = iic::get_reference_poses_from_global_plan(
    pose_in_planning_frame,
    goal_pose_should_be_reached_at_given_step,
    global_plan_in_planning_frame,
    desired_velocity,
    mpc_cycle_time,
    length_prediction_horizon
  );
  this->reference_heading_angles = iic::get_reference_heading_angles(this->reference_poses_as_path, this->goal_pose_should_be_reached_at_given_step);
  // this->relevant_poses_of_global_plan_pub_->publish(referencePoses);
  this->reference_velocities = casadi::DM::ones(1, length_prediction_horizon + 1);
  for(int k=0; k<(length_prediction_horizon+1); k++){
    if(goal_pose_should_be_reached_at_given_step[k])
    this->reference_velocities(0,k) = 0.0;
    else
    this->reference_velocities(0,k) = desired_velocity;
  }
  this->reference_points = casadi::DM::ones(2, length_prediction_horizon + 1);
  for(int k=0; k<(length_prediction_horizon+1); k++){
    reference_points(0,k) = this->reference_poses_as_path.poses[k].pose.position.x;
    reference_points(1,k) = this->reference_poses_as_path.poses[k].pose.position.y;
  }
}


casadi::DM ReferencesToMPC::get_time_dependent_weights(const nav_msgs::msg::Path & waypoints_in_planning_frame, const double weights_k_at_waypoints){
  casadi::DM weights_k = casadi::DM::ones(this->length_prediction_horizon + 1);
  bool navigating_through_waypoints = waypoints_in_planning_frame.poses.size() > 0;
  if(navigating_through_waypoints){
    double distance_between_reference_poses = this->desired_velocity * this->mpc_cycle_time;
    int search_start = 1;
    for(const geometry_msgs::msg::PoseStamped &waypoint : waypoints_in_planning_frame.poses){
      /* Iterate through all waypoints and find for every waypoint the closest reference pose.
      * This pose (or the time step when I want to reach this pose) gets a larger weight. The other ones get the value 1.0.
      * Only increase the weight for waypoints that are within the prediction horizon. The waypoints are sorted and lie on the global plan,
      * from which the reference poses are taken as well. Therefore for every waypoint within the prediction horizon, there exists a reference pose
      * which is less that `distance_between_reference_poses` away from the waypoint.
      * Since waypoints and reference poses are sorted, I don't have to start the search at i=0 agin, if I aleady found the reference pose
      * corresponding to the previous waypoint. If one waypoint is outside the prediction horizon, all following waypoints are as well.
      */
      int index_closest = 0;
      double smallest_distance = nav2_util::geometry_utils::euclidean_distance(waypoint.pose, this->reference_poses_as_path.poses[0].pose);
      for(int i=search_start; i<=(this->length_prediction_horizon+1); i++){
          double distance = nav2_util::geometry_utils::euclidean_distance(waypoint.pose, this->reference_poses_as_path.poses[i].pose);
          if(distance < smallest_distance){
              index_closest = i;
              smallest_distance = distance;
          }
      }
      bool waypoint_is_outside_of_prediction_horizon = smallest_distance > distance_between_reference_poses; 
      if(waypoint_is_outside_of_prediction_horizon){
          break;
      }
      weights_k(index_closest) = weights_k_at_waypoints;
      search_start = index_closest;
    }
  }
  return weights_k;
}

} // namespace iic