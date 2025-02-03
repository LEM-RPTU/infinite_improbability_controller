#include "iic_pure_pursuit/mpc_problem.hpp"

namespace mpc_problem{
bool create_mpc_problem(MPCParameters mpc_params, std::string python_script_path, rclcpp::Logger logger){
    std::string python_args = "";
    if(mpc_params.use_runge_kutta_4){
        python_args += " --use_rk4";
    }
    else{
        // default is euler-method
    } 
    if(mpc_params.use_max_cpu_time){
        //see https://coin-or.github.io/Ipopt/OPTIONS.html max_cpu_time
        python_args += " --use_max_cpu_time";
    }else{
        // 
    }
    python_args += " --mpc_cycle_time " + num_2_str(mpc_params.mpc_cycle_time);
    python_args += " --length_prediction_horizon " + num_2_str(mpc_params.prediction_horizon);
    python_args += " --state_const_tolerance " + num_2_str(mpc_params.state_const_tolerance);
    python_args += " --desired_velocity " + num_2_str(mpc_params.desired_velocity);
    python_args += " --max_linear_velocity " + num_2_str(mpc_params.max_linear_velocity);
    python_args += " --max_angular_velocity " + num_2_str(mpc_params.max_angular_velocity);
    python_args += " --max_linear_acceleration " + num_2_str(mpc_params.max_linear_acceleration);
    python_args += " --max_angular_acceleration " + num_2_str(mpc_params.max_angular_acceleration);
    python_args += " --w_pos " + num_2_str(mpc_params.weight_position);
    python_args += " --w_lin_vel " + num_2_str(mpc_params.weight_linear_velocity);
    python_args += " --w_lin_acc " + num_2_str(mpc_params.weight_linear_acceleration);
    python_args += " --w_ang_acc " + num_2_str(mpc_params.weight_angular_acceleration);
    python_args += " --w_radius " + num_2_str(mpc_params.weight_radius);
    python_args += " --w_avoid_getting_stuck " + num_2_str(mpc_params.weight_avoid_getting_stuck);
    python_args += " --output_file " + mpc_params.output_file;
    std::string python_file_with_arguments = python_script_path+python_args;
    //
    int returnCode = system(("python3 "+python_file_with_arguments).c_str());
    if (returnCode != 0){
        RCLCPP_FATAL(logger, "Something went wrong while calling: %s", python_file_with_arguments.c_str());
        return false;
    }else{
        RCLCPP_INFO(logger, "Successfully called %s to create MPC problem", python_script_path.c_str());
        return true;
    }
}
casadi::Function load_mpc_problem(std::string casadi_file_path){
    casadi::SX a = casadi::SX::sym("a");
    casadi::Function loadFunc("loadFunc", {a}, {10*a}); //an arbitrary function just to load another function
    return loadFunc.load(casadi_file_path);
}
std::string num_2_str(double num){
    std::ostringstream oss;
    oss << num;
    return oss.str();
}
} // namespace mpc_problem

