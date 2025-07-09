#ifndef KINEMATIC_INFO_HPP
#define KINEMATIC_INFO_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <casadi/casadi.hpp>
#include "ament_index_cpp/get_package_share_directory.hpp"

namespace iic{

class KinematicInformation{

  public:

  KinematicInformation();

  /**
   * @brief Constructor: already loads infos and discrete model from python.
   * 
   * @param logger 
   * @param kinematic_type type of the kinematic (e.g. "differential" or "ackermann").
   * This has to match the name of the python script that defines the kinematic model (inside directory python_casadi/kinematics).
   * @param use_rk4 whether to use runge kutta 4 or Euler method for discretising the state space model.
   */
  KinematicInformation(
    rclcpp::Logger & logger, const std::string & kinematic_type, const bool use_rk4
  );
  std::string name;
  std::string description;
  int state_dimension;
  int input_dimension;
  int parameter_dimension;
  std::map<std::string, int> state_index;
  std::map<std::string, int> input_index;
  std::map<std::string, int> parameter_index;
  std::map<std::string, double> parameter_defaults;
  std::map<std::string, std::string> parameter_description; // optional
  std::map<std::string, double> kinematic_params_values; // loaded from ROS parameters
  casadi::DM kinematic_params_values_as_casadi_dm;
  std::vector<std::string> default_mpc_components;
  rclcpp::Logger* logger;

  void call_python_to_export_infos_into_json(const std::string& python_script_kinematic, const std::string & kinematic_type);
  void call_python_to_export_discrete_model(const std::string& python_script_kinematic, const std::string & kinematic_type, const bool use_rk4);
  void load_infos_from_json_file(const std::string& kinematic_info_path);
  void load_time_discrete_model(const std::string & discrete_model_path);
  void print() const;
  void check_for_necessary_entries() const;
  void save_values_of_kinematic_params(const std::map<std::string, double> & kinematic_params);

  casadi::Function time_discrete_model;
  private:
  void parse_index(const std::string& value, std::map<std::string, int>& index);
  std::vector<std::string> necessary_states;
  std::vector<std::string> necessary_inputs;
  
};

} // namespace iic

#endif // KINEMATIC_INFO_HPP