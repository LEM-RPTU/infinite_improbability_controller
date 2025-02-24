#ifndef MPC_PROBLEM_HPP
#define MPC_PROBLEM_HPP

#include <string>
#include "rclcpp/rclcpp.hpp"
#include <nlohmann/json.hpp>
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include <casadi/casadi.hpp>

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

class MPCParameters {
    public:

        double mpc_cycle_time;    
        bool use_runge_kutta_4; // false is Euler-Method   
        bool use_max_cpu_time;  
        unsigned int prediction_horizon;
        double state_const_tolerance;
        double max_linear_velocity;
        double max_angular_velocity;
        double max_linear_acceleration;
        double max_angular_acceleration;
        double weight_position;        
        double weight_heading;        
        double weight_linear_velocity;   
        double weight_linear_acceleration; 
        double weight_angular_acceleration;
        double weight_radius;          
        double weight_avoid_getting_stuck; 
        double weight_slag_static_obstacles; 
        std::string mpc_file_name;
        std::string kinematic_file_name; 
        int max_number_obstacles;
        int max_number_verteces_per_obstacles;
        double sigmoid_scaling_const;

        rclcpp_lifecycle::LifecycleNode::WeakPtr node;
        std::string plugin_name;

        MPCParameters(rclcpp_lifecycle::LifecycleNode::WeakPtr node_weak_ptr, std::string plugin_name);
        MPCParameters();
        void get_parameters();
};

bool create_mpc_problem(MPCParameters mpc_params, std::string python_script_path);
casadi::Function load_casadi_function(std::string casadi_file_path);
std::string num_2_str(double num);
} // namespace mpc_problem

#endif // MPC_PROBLEM_HPP