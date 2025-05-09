#ifndef MPC_PROBLEM_HPP
#define MPC_PROBLEM_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <casadi/casadi.hpp>
#include "nav_msgs/msg/path.hpp"
#include "iic_pure_pursuit/parameter_handler.hpp"

namespace iic{

class MPCproblem{

  /* idea for later:
   * could store the objects reference_to_mpc and polygon_obstacles within this class.
   * Then I don't need to work with shared pointer. The MPC.solve() could directly
   * call references_to_mpc.update() and access the variables inside references_to_mpc
   * directly. Same for polygon_obstacles.*/
  public:

  MPCproblem();

  casadi::DM states_initial_guess;
  casadi::DM control_inputs_initial_guess;
  rclcpp::Time time_at_end_of_last_cycle;
  casadi::DM state_at_end_of_last_cycle;
  casadi::DM input_since_last_cycle;
  std::shared_ptr<nav_msgs::msg::Path> waypoints_in_planning_frame;


};

bool create_mpc_problem(iic_pure_pursuit::ParameterHandler mpc_params, std::string python_script_path);
} // namespace iic

#endif // MPC_PROBLEM_HPP