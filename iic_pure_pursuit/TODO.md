# TO-DOs

## Features

1. Skip the save-to-file in python and load-from-file in C++, and instead just load the python-output directly. Possible?
2. Implement multiple kinematics 
    - Ackermann
    - Double Ackermann
    - Kiwi-Drive / Omni-Wheel
    - ...
3. Using `costmap_ros->getGlobalFrameID()` makes more sense than hardcoding the frame ID `map` directly into the code.
4. In `create_mpc_problem.py`, try out the new variant of the initial guess (which is already there but commented out) Compare the performance. 
5. Use of `LifecyclePublisher` instead of regular `publisher`. Why? See `pure_pursuit_iic.hpp`:
```cpp
# pure_pursuit_iic.hpp
  nav_msgs::msg::Path global_plan_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> global_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> relevant_poses_of_global_plan_pub_;
  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>> computation_time_pub_;

  rclcpp::Client<nav2_iic_interfaces::srv::MpcCalculation>::SharedPtr mpcCalculationClient;
  rclcpp::Service<nav2_iic_interfaces::srv::GiveWaypointsToMpc>::SharedPtr give_waypoints_to_mpc_srv;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr local_path_pub;

```
6. Implement the computation time compensation. 
 - Update the expected computation time at runtime
7. Pre-Compute the MPC for the next cycle and use the solution as a warmstart. 
8. Adjust the `initial_guess` so that the heading matches the heading of the current pose. 
    - Caution: `initial_guess` spans the entire horizon $N$, so apply the same offset throughout, not just to $x_k$
9. Cost function weights on heading to prefer forward movement over backward movement
    - Problem: Due to the state equation, the heading can emerge as $1.5\pi$ even though the reference heading is set to $−0.5\pi$. These are the same angles, so the cost function should be zero in this case.
        - Solution A: Need a cost function that is periodic with $2\pi$ Example: $sin⁡2(0.5⋅(\theta−\theta_{ref}))$
        - Solution B: Use modulo operation. Example: $(mod(\theta−\theta_{ref}−\pi,2\pi)−\pi)^2$ 
10. The desired velocity should be set to $0$ for the time after the end of the reference path is reached. 
    - The time at which the end is reached can be easily determined alongside in `getReferencePosesFromGlobalPlan()`
    - Compare the computation time before and after this change!
11. <del> Implement `setSpeedLimit()` </del>
12. Keep the maximum and desired velocity as CasADi parameters. Reason: use in `setSpeedLimit()`. 
    - The variables `glb` and `gub` are only used when the solver is called symbolically. At that point, `glb` and `gub` should be allowed as `casadi.MX` variables. Therefore, I could define `max_linear_velocity` as an input to `mpc_cycle_func` (rather than as a parameter of the optimization problem), which avoids splitting the constraint `-max_linear_velocity < linear_velocities[k] < max_linear_velocity`.
    - Compare other implementations like [hier in line 468](https://github.com/ros-navigation/navigation2/blob/main/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp)
    - Compare computation time before and after this change

## Tests

1. Does the selection of waypoints work as intended? 
    -  Find the selected poses with indices and publish them for debugging
2. Regarding the line `bool navigating_through_waypoints = this->waypoints.poses.size() > 0`. When executing `NavigateToPose` after having previously executed `NavigateThroughPoses`, could old waypoints still be present in `this->waypoints`, or are they overwritten? 
3. Use `mpc_cycle_func` with `casadi.SX` instead of  `casasdi.MX`. Should be more performant. Does it even work?