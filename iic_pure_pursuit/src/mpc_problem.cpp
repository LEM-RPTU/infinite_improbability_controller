#include "iic_pure_pursuit/mpc_problem.hpp"
#include "iic_pure_pursuit/infinite_improbability_controller.hpp"

namespace iic{


bool create_mpc_problem(iic_pure_pursuit::ParameterHandler mpc_params, std::string python_script_path){
  std::string python_args = "";
  if(mpc_params.use_rk4){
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
  python_args += " --mpc_cycle_time " + iic::num_2_str(mpc_params.mpc_cycle_time);
  python_args += " --length_prediction_horizon " + iic::num_2_str(mpc_params.length_prediction_horizon);
  python_args += " --state_const_tolerance " + iic::num_2_str(mpc_params.state_const_tolerance);
  python_args += " --max_linear_velocity " + iic::num_2_str(mpc_params.max_linear_velocity);
  python_args += " --max_angular_velocity " + iic::num_2_str(mpc_params.max_angular_velocity);
  python_args += " --max_linear_acceleration " + iic::num_2_str(mpc_params.max_linear_acceleration);
  python_args += " --max_angular_acceleration " + iic::num_2_str(mpc_params.max_angular_acceleration);
  python_args += " --w_pos " + iic::num_2_str(mpc_params.w_pos);
  python_args += " --w_heading " + iic::num_2_str(mpc_params.w_heading);
  python_args += " --w_lin_vel " + iic::num_2_str(mpc_params.w_lin_vel);
  python_args += " --w_lin_acc " + iic::num_2_str(mpc_params.w_lin_acc);
  python_args += " --w_ang_acc " + iic::num_2_str(mpc_params.w_ang_acc);
  python_args += " --w_radius " + iic::num_2_str(mpc_params.w_radius);
  python_args += " --w_avoid_getting_stuck " + iic::num_2_str(mpc_params.w_avoid_getting_stuck);
  python_args += " --w_slag_static_obstacles " + iic::num_2_str(mpc_params.w_slag_static_obstacles);
  python_args += " --mpc_file_name " + mpc_params.mpc_file_name;
  python_args += " --kinematic_file_name " + mpc_params.kinematic_file_name;
  python_args += " --max_number_obstacles " + iic::num_2_str(mpc_params.max_number_obstacles);
  python_args += " --max_number_verteces_per_obstacles " + iic::num_2_str(mpc_params.max_number_verteces_per_obstacles);
  python_args += " --sigmoid_scaling_const " + iic::num_2_str(mpc_params.sigmoid_scaling_const);
  std::string python_file_with_arguments = python_script_path+python_args;
  int returnCode = system(("python3 "+python_file_with_arguments).c_str());
  if (returnCode != 0){
    return false;
  }else{
    return true;
  }
}

} // namespace iic


