#ifndef MPC_PROBLEM_HPP
#define MPC_PROBLEM_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <casadi/casadi.hpp>
#include "iic_pure_pursuit/parameter_handler.hpp"

namespace iic{

class MPCproblem{

  public:

  MPCproblem();
};

bool create_mpc_problem(iic_pure_pursuit::ParameterHandler mpc_params, std::string python_script_path);
} // namespace iic

#endif // MPC_PROBLEM_HPP