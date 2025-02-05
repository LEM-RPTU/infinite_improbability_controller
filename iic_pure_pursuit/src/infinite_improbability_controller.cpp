#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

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
