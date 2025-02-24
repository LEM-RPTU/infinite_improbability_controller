#ifndef MPC_PROBLEM_HPP
#define MPC_PROBLEM_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include <casadi/casadi.hpp>
#include "iic_pure_pursuit/parameter_handler.hpp"

namespace mpc_problem{
class KinematicInformation{
    public:
        KinematicInformation();
        std::string name;
        float sample_time;
        int state_dimension;
        int input_dimension;
        int parameter_dimension;
        std::map<std::string, int> state_index;
        std::map<std::string, int> input_index;
        std::map<std::string, int> parameter_index;

        // Load from custom config file
        void load_from_config(const std::string& filename);
        void print() const;
        void check_for_necessary_entries(rclcpp::Logger &logger) const;
    private:
        void parse_index(const std::string& value, std::map<std::string, int>& index);
        std::vector<std::string> necessary_states;
        std::vector<std::string> necessary_inputs;
};

bool create_mpc_problem(iic_pure_pursuit::ParameterHandler mpc_params, std::string python_script_path);
casadi::Function load_casadi_function(std::string casadi_file_path);
std::string num_2_str(double num);
} // namespace mpc_problem

#endif // MPC_PROBLEM_HPP