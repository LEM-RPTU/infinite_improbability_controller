#ifndef REFERENCES_TO_MPC_HPP
#define REFERENCES_TO_MPC_HPP

#include <vector>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_util/geometry_utils.hpp>
#include "casadi/casadi.hpp"
#include "tf2_ros/tf2_ros/buffer.h"
#include "nav2_costmap_2d/nav2_costmap_2d/costmap_2d_ros.hpp"
#include "iic_pure_pursuit/mpc_problem.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"


namespace iic{

class ReferencesToMPC{
public:
  // ReferencesToMPC():desired_velocity(0.0),mpc_cycle_time(0.0),length_prediction_horizon(0){}; // TODO: remove this constructor when not needed any more
  ReferencesToMPC(
    const double desired_velocity,
    const double mpc_cycle_time,
    const int length_prediction_horizon
  );

  // parameters
  double desired_velocity;
  double mpc_cycle_time;
  int length_prediction_horizon;

  // results
  nav_msgs::msg::Path reference_poses_as_path;
  casadi::DM reference_points;
  casadi::DM reference_heading_angles;
  casadi::DM reference_velocities;
  std::vector<bool> goal_pose_should_be_reached_at_given_step;


  void update(const geometry_msgs::msg::PoseStamped & pose_in_planning_frame, const nav_msgs::msg::Path & global_plan_in_planning_frame);


 /**
  * @brief Get the time dependent weights object (important for navigate_through_poses)
  * To drive very precisely through the waypoints, the weight for the time steps, when I
  * expect to be at the waypoint, is increased. The corresponding weights for the different
  * time steps are calculated here. The weights are set to 1.0 for all time steps, except for the time steps
  * where I expect to be at the waypoint. For these time steps, the weights are set to weights_k_at_waypoints.
  * 
  * @param waypoints_in_planning_frame waypoints that I should navigate through (if using nav_through_poses) already transformed to the planning frame
  * @param weights_k_at_waypoints factor by how much the weights should be increased at the waypoints
  * @return casadi::DM weights that depend on the discrete time. (as vector of length N+1)
  */
  casadi::DM get_time_dependent_weights(const nav_msgs::msg::Path & waypoints_in_planning_frame, const double weights_k_at_waypoints);


  /**
   * @brief Extracts reference poses from the global plan for MPC.
   * 
   * The global plan consists of a dense list of poses without time stamps. 
   * This function selects these poses assuming the robot will follow the global plan with
   * the desired velocity.
   *
   * @param pose_in_planning_frame The current pose of the robot in the planning frame
   * (defined in local costmap typically as `map` or `odom`).
   */
  nav_msgs::msg::Path get_reference_poses_from_global_plan(
    const geometry_msgs::msg::PoseStamped & pose_in_planning_frame,
    const nav_msgs::msg::Path & global_plan_in_planning_frame
  );


  /**
   * @brief Get the reference heading angles based on the direction of the vector connecting
   * the previous and the next reference pose. Exceptions to this rule:
   * - If the goal pose should be reached at the corresponding time step, the heading angle is
   *   set to the heading of the final reference pose
   * 
   * @return reference heading angles as a casadi::DM vector of length N+1
   */
  casadi::DM get_reference_heading_angles();


  /**
   * @brief Get the reference velocities.
   * For most time steps, the reference velocity is set to the desired velocity.
   * Only for the time steps, where the goal pose should be reached, the reference velocity is set to 0.
   * 
   * @return reference velocity as casadi::DM 
   */
  casadi::DM get_reference_velocities();

};

} //namespace iic
#endif // REFERENCES_TO_MPC_HPP