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
  KinematicInformation(
    rclcpp::Logger & logger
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
  rclcpp::Logger* logger;

  // Load from custom config file
  void load_infos_from_json_file(const std::string& kinematic_info_path);
  void print() const;
  void check_for_necessary_entries() const;
  void load_time_discrete_model(const std::string & discrete_model_path);

  casadi::Function time_discrete_model;
  casadi::DM kinematic_params;
  private:
  void parse_index(const std::string& value, std::map<std::string, int>& index);
  std::vector<std::string> necessary_states;
  std::vector<std::string> necessary_inputs;
  
};

} // namespace iic

#endif // KINEMATIC_INFO_HPP