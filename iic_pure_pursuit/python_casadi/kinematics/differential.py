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
    default_mpc_components = ['lqr_for_differential']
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



def add_kinematic_specific_constraints(kinematic_params_as_dict:dict, N:int, state_trajectory:casadi.SX, input_trajectory:casadi.SX, constraints:dict):
  # kinematik information:
  kinematic_info = get_kinematic_information()
  # states:
  x                  = state_trajectory[kinematic_info.state_index["x"],:]
  y                  = state_trajectory[kinematic_info.state_index["y"],:]
  heading_angle      = state_trajectory[kinematic_info.state_index["heading_angle"],:]
  linear_velocities  = state_trajectory[kinematic_info.state_index["linear_velocity"],:]
  angular_velocities = state_trajectory[kinematic_info.state_index["angular_velocity"],:]
  # inputs:
  linear_accelerations  = input_trajectory[kinematic_info.input_index["linear_acceleration"],:]
  angular_accelerations = input_trajectory[kinematic_info.input_index["angular_acceleration"],:]
  # kinematic parameters:
  max_linear_velocity      = kinematic_params_as_dict['max_linear_velocity']
  max_angular_velocity     = kinematic_params_as_dict['max_angular_velocity']
  max_linear_acceleration  = kinematic_params_as_dict['max_linear_acceleration']
  max_angular_acceleration = kinematic_params_as_dict['max_angular_acceleration']

  g:casadi.SX = constraints['g']
  glb:list = constraints['glb']
  gub:list = constraints['gub']
  labels:list = constraints['labels'] # one (name, k) per row of g, only used for visualization

  # state constraints
  for k in range(1, N+1): # k = 1 ... N
    # linear velocities:
    g = casadi.vertcat(g, linear_velocities[k])
    glb.append(-max_linear_velocity)
    gub.append(max_linear_velocity)
    labels.append(("linear_velocity", k))
    # angular velocities:
    g = casadi.vertcat(g, angular_velocities[k])
    glb.append(-max_angular_velocity)
    gub.append(max_angular_velocity)
    labels.append(("angular_velocity", k))
  
  # input constraints
  for k in range(N): # k = 0 ... N-1
    # linear accelerations
    g = casadi.vertcat(g, linear_accelerations[k])
    glb.append(-max_linear_acceleration)
    gub.append(max_linear_acceleration)
    labels.append(("linear_acceleration", k))
    # angular accelerations
    g = casadi.vertcat(g, angular_accelerations[k])
    glb.append(-max_angular_acceleration)
    gub.append(max_angular_acceleration)
    labels.append(("angular_acceleration", k))

  # constraints depending on states and inputs
  for k in range(N): # k = 0 ... N-1
    pass
  
  # writing back to the dictionary, because after reassigning (e.g. with 'g = casadi.vertcat(g, ...)') the entry constraints['g'] does not get updated
  constraints['g'] = g
  constraints['glb'] = glb
  constraints['gub'] = gub
  constraints['labels'] = labels



def get_cmd_vel_as_dict(kinematic_params_as_dict:dict, N:int, optimal_state_trajectory:casadi.MX, optimal_input_trajectory:casadi.MX) -> kinematic.TwistAsDict:
  # kinematik information:
  kinematic_info = get_kinematic_information()
  # states:
  x                  = optimal_state_trajectory[kinematic_info.state_index["x"],:]
  y                  = optimal_state_trajectory[kinematic_info.state_index["y"],:]
  heading_angle      = optimal_state_trajectory[kinematic_info.state_index["heading_angle"],:]
  linear_velocities  = optimal_state_trajectory[kinematic_info.state_index["linear_velocity"],:]
  angular_velocities = optimal_state_trajectory[kinematic_info.state_index["angular_velocity"],:]
  # inputs:
  linear_accelerations  = optimal_input_trajectory[kinematic_info.input_index["linear_acceleration"],:]
  angular_accelerations = optimal_input_trajectory[kinematic_info.input_index["angular_acceleration"],:]
  # kinematic parameters:
  max_linear_velocity      = kinematic_params_as_dict['max_linear_velocity']
  max_angular_velocity     = kinematic_params_as_dict['max_angular_velocity']
  max_linear_acceleration  = kinematic_params_as_dict['max_linear_acceleration']
  max_angular_acceleration = kinematic_params_as_dict['max_angular_acceleration']

  # define the cmd_vel message (=return value of the controller plugin)
  # keep in mind, that our own veloctiy smoother will linearly interpolate between the last 2 received cmd_vel messages
  # Therefore you can't return acceleration[0], but typically velocity[1]
  cmd_vel_as_dict = kinematic.TwistAsDict()
  cmd_vel_as_dict.linear_x = linear_velocities[1]
  cmd_vel_as_dict.linear_y = 0.0
  cmd_vel_as_dict.linear_z = 0.0
  cmd_vel_as_dict.angular_x = 0.0
  cmd_vel_as_dict.angular_y = 0.0
  cmd_vel_as_dict.angular_z = angular_velocities[1]

  return cmd_vel_as_dict