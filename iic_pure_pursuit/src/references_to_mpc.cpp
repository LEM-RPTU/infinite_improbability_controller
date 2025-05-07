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