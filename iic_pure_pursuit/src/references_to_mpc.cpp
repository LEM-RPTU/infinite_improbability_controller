#include "iic_pure_pursuit/references_to_mpc.hpp"

namespace iic{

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
  this->reference_poses_as_path = get_reference_poses_from_global_plan(pose_in_planning_frame, global_plan_in_planning_frame);
  this->reference_heading_angles = get_reference_heading_angles();
  this->reference_velocities = get_reference_velocities();

  // TODO: maybe consider a deceleration phase (e.g with max acceleration) before the goal pose while generating the reference poses and velocities.
  //       Then the calculation of poses and velocities would have to be done together.

  // TODO: suggestion to restructure this class:
  //       Call constructor while initialization of the controller and give it pointers to parameters (e.g. length_prediction_horizon, mpc_cycle_time, desired_velocity).
  //       In every cycle, you would then just call references.update() instead of generating a new object every cycle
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


nav_msgs::msg::Path ReferencesToMPC::get_reference_poses_from_global_plan(
  const geometry_msgs::msg::PoseStamped & pose_in_planning_frame,
  const nav_msgs::msg::Path & global_plan_in_planning_frame
){
  nav_msgs::msg::Path referencePoses;
  this->goal_pose_should_be_reached_at_given_step.clear();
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
  this->goal_pose_should_be_reached_at_given_step.push_back(false);
  double desired_distance = this->desired_velocity * this->mpc_cycle_time;
  double path_length = 0.0; // length in meter (not number of entries)
  int k = 1; // already found reference for k=0, so I start at k=1
  for(int i = indexClosest+1; ((i < planLength) & (k <= this->length_prediction_horizon)); i++){
    path_length += nav2_util::geometry_utils::euclidean_distance(global_plan_in_planning_frame.poses[i], global_plan_in_planning_frame.poses[i-1]);
    if(path_length > k * desired_distance){
      referencePoses.poses.push_back(global_plan_in_planning_frame.poses[i]);
      this->goal_pose_should_be_reached_at_given_step.push_back(false);
      k++;
    }else{
      // nothing
    }
  }
  // if global_plan_ is too short, fill up until we have N+1 reference points
  while(referencePoses.poses.size() < static_cast<unsigned long int>(this->length_prediction_horizon + 1)){ 
    referencePoses.poses.push_back(global_plan_in_planning_frame.poses[planLength-1]);
    this->goal_pose_should_be_reached_at_given_step.push_back(true);
  }
  // convert to casadi::DM as well
  this->reference_points = casadi::DM::ones(2, this->length_prediction_horizon + 1);
  for(int k=0; k<(this->length_prediction_horizon+1); k++){
    this->reference_points(0,k) = referencePoses.poses[k].pose.position.x;
    this->reference_points(1,k) = referencePoses.poses[k].pose.position.y;
  }
  return referencePoses;
}


casadi::DM ReferencesToMPC::get_reference_heading_angles(){
  // TODO: Here could be one further exception:
  // If a time step corresponds to a waypoint, maybe we want the orientation of the corresponding waypoint
  casadi::DM reference_heading_angles = casadi::DM::zeros(1, this->reference_poses_as_path.poses.size());
  for(int i=0; i<this->reference_poses_as_path.poses.size(); i++){
    if(this->goal_pose_should_be_reached_at_given_step[i]){
      // If 'i' corresponds to a point, where we plan to have reached the final goal-pose already, the corresponding referencePose already has a more meaningful orientation. Just keep it!
      reference_heading_angles(0,i) = iic::get_heading_angle(this->reference_poses_as_path.poses[i]);
      continue;
    }
    geometry_msgs::msg::Point previous_point;
    geometry_msgs::msg::Point next_point;
    if((i-1) >= 0)
      previous_point = this->reference_poses_as_path.poses[i-1].pose.position;
    else
      previous_point = this->reference_poses_as_path.poses[0].pose.position;
    if((i+1) <= (this->reference_poses_as_path.poses.size()-1))
      next_point = this->reference_poses_as_path.poses[i+1].pose.position;
    else
      next_point = this->reference_poses_as_path.poses.back().pose.position;
    geometry_msgs::msg::Vector3 direction_vec = iic::get_vector_from_point_to_point(previous_point, next_point);
    double reference_heading_angle = iic::get_angle_of_vector(direction_vec);
    reference_heading_angles(0,i) = reference_heading_angle;
    this->reference_poses_as_path.poses[i].pose.orientation = iic::heading_angle_to_quaternion(reference_heading_angle);
  }
  return reference_heading_angles;
}


casadi::DM ReferencesToMPC::get_reference_velocities(){
  casadi::DM velocities = casadi::DM::ones(1, this->length_prediction_horizon + 1);
  for(int k=0; k<(this->length_prediction_horizon+1); k++){
    if(goal_pose_should_be_reached_at_given_step[k])
      velocities(0,k) = 0.0;
    else
      velocities(0,k) = this->desired_velocity;
  }
  return velocities;
}

} // namespace iic