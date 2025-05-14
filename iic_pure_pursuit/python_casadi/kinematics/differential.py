import casadi as casadi
try:
  from . import kinematic # only this works, if I import it into create_mpc_problem.py
except Exception:
  import kinematic # only this works, if I import it into kinematics/kinematic.py


def get_kinematic_information() -> kinematic.KinematicInformation:
  kinematic_info = kinematic.KinematicInformation(
    name="differential",
    description="Differential drive or skit steered robot assuming the base frame is between the wheels (approximated as unicycle model)",
    state_dimension = 5, 
    input_dimension = 2,
    parameter_dimension = 4,
    state_index={
      'x': 0, 
      'y': 1,
      'heading_angle': 2, 
      'linear_velocity': 3, 
      'angular_velocity': 4},
    input_index={
      'linear_acceleration': 0, 
      'angular_acceleration': 1
    },
    parameter_index={
      'max_linear_velocity': 0,
      'max_angular_velocity': 1,
      'max_linear_acceleration': 2,
      'max_angular_acceleration': 3,
    },
    parameter_defaults={
      'max_linear_velocity': 0.7,
      'max_angular_velocity': 0.3,
      'max_linear_acceleration': 0.7,
      'max_angular_acceleration': 0.1,
    },
    parameter_description={
      'max_linear_velocity': "linear velocity stays between +/- max_linear_velocity",
      'max_angular_velocity': "angular velocity stays between +/- max_angular_velocity",
      'max_linear_acceleration': "linear acceleration stays between +/- max_linear_acceleration",
      'max_angular_acceleration': "angular acceleration stays between +/- max_angular_acceleration",
    },
  )
  return kinematic_info



def get_time_discrete_model(use_rk4: bool) -> casadi.Function:
  kinematic_info = get_kinematic_information()
  state = casadi.SX.sym('state', kinematic_info.state_dimension)                         
  control_input = casadi.SX.sym('control_input', kinematic_info.input_dimension) 
  parameters = casadi.SX.sym('parameters', kinematic_info.parameter_dimension)
  state_dot = casadi.SX.zeros(kinematic_info.state_dimension)

  state_dot[0] = casadi.cos(state[2])*state[3] # x_dot = linear_velocity * cos(heading_angle)
  state_dot[1] = casadi.sin(state[2])*state[3] # y_dot = linear_velocity * sin(heading_angle)
  state_dot[2] = state[4]                      # heading_angle_dot = angular_velocity
  state_dot[3] = control_input[0]              # linear_velocity_dot = linear_acceleration
  state_dot[4] = control_input[1]              # angular_velocity_dot = angular_acceleration
  continuous_ssm = casadi.Function('continuous_ssm', [state, control_input, parameters], [state_dot])

  discrete_ssm = kinematic.get_time_discrete_model(continuous_ssm, use_rk4, kinematic_info)
    
  return discrete_ssm


# TODO: add casadi.Function, for how to calculate cmd_vel based on the first 2 states and the first 2 inputs (assuming N >= 2)

# TODO: add systematic interface to define kinematic specific constraints.
# The limits (e.g. max steering angle, max acceleration) should be kinematic_parameters too.
# inputs to that function: N, state_trajectory, input_trajectory, kinematic_parameters, cost, g, glb, gub
# Attention: "g = casadi.vertcat(g, ...)" will not modify the original g. (Pass by reference does not work with reassigning)
# Solution: use dictionary (e.g. named optimisation_problem) and only reassign entries in the dictionary (not the discionary itself).