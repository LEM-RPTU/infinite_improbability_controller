#ifndef MPC_PROBLEM_HPP
#define MPC_PROBLEM_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <casadi/casadi.hpp>
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "iic_pure_pursuit/references_to_mpc.hpp"
#include "iic_pure_pursuit/parameter_handler.hpp"
#include "iic_pure_pursuit/kinematic_info.hpp"
#include "iic_pure_pursuit/polygon_obstacles.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

namespace iic{

class MPCproblem{

  /* idea for later:
   * could store the objects reference_to_mpc and polygon_obstacles within this class.
   * Then I don't need to work with shared pointer. The MPC.solve() could directly
   * call references_to_mpc.update() and access the variables inside references_to_mpc
   * directly. Same for polygon_obstacles.*/
  public:

  MPCproblem(){};
  MPCproblem(
    const iic_pure_pursuit::ParameterHandler & params,
    const iic::KinematicInformation & kinematic_info,
    const rclcpp::Time & now,
    rclcpp::Logger & logger
  );

  // variables that change every cycle
  casadi::DM states_initial_guess;
  casadi::DM control_inputs_initial_guess;
  rclcpp::Time time_at_end_of_last_cycle;
  casadi::DM state_at_end_of_last_cycle;
  casadi::DM input_since_last_cycle;
  struct{
    casadi::DM optimal_control_inputs;
    casadi::DM optimal_states;
  } latest_result;
  

  // iic::ReferencesToMPC references; // TODO: add this later
  // iic::PolygonObstacles polygon_obstacles; // TODO: add this later
  // nav_msgs::msg::Path & waypoints_in_planning_frame {};
  iic::KinematicInformation kinematic_info;
  iic_pure_pursuit::ParameterHandler params;
  casadi::Function mpc_solver;
  rclcpp::Logger* logger;

  void initialize_variables(const rclcpp::Time & now);


  geometry_msgs::msg::TwistStamped solve(nav_msgs::msg::Path & waypoints_in_planning_frame, const casadi::DM & initial_state, const iic::ReferencesToMPC & references, const iic::PolygonObstacles & polygon_obstacles);


  nav_msgs::msg::Path get_local_plan(rclcpp::Time now, const std::string & frame_id);


  void call_python_to_export_mpc_problem(std::string python_script_defining_mpc_problem);

  
  void load_mpc_problem_from_file(const std::string & exported_mpc_problem_definition);


  geometry_msgs::msg::TwistStamped get_cmd_vel(const casadi::DM & cmd_vel_casadi_equivalent);

};

} // namespace iic

#endif // MPC_PROBLEM_HPP