import casadi as casadi
try:
  from . import kinematic # only this works, if I import it into create_mpc_problem.py
except Exception:
  import kinematic # only this works, if I import it into kinematics/kinematic.py


def get_kinematic_information() -> kinematic.KinematicInformation:
  kinematic_info = kinematic.KinematicInformation(
    name="ackermann",
    description="Ackermann model (approximated as bicycle model) whose reference point is the middle of the rear axle (frame rear_axis of the rccar)",
    state_dimension = 5,
    input_dimension = 2,
    parameter_dimension = 6,
    state_index={
      'x': 0, 
      'y': 1, 
      'heading_angle': 2, 
      'linear_velocity': 3,
      'steering_angle': 4
    },
    input_index={
      'linear_acceleration': 0, 
      'steering_angular_velocity': 1
    },
    parameter_index={
      'axis_distance': 0,
      'max_steering_angle': 1,
      'max_linear_velocity': 2,
      'max_angular_velocity': 3,
      'max_linear_acceleration': 4,
      'max_steering_angular_velocity': 5
    },
    parameter_defaults={
      'axis_distance': 0.328,                 # rccar (rccar_description: 2 * wheel_xoff)
      'max_steering_angle': 0.5,              # rccar (steering_limit of the Gazebo AckermannSteering plugin)
      'max_linear_velocity': 0.7,
      'max_angular_velocity': 1.0,
      'max_linear_acceleration': 0.7,
      'max_steering_angular_velocity': 1.0    # guess, to be checked on the real rccar
    },
    parameter_description={
      'axis_distance': 'distance between front and rear axis',
      'max_steering_angle': 'steering angle stays between +/- max_steering_angle (given in radians)',
      'max_linear_velocity': 'linear velocity stays between +/- max_linear_velocity',
      'max_angular_velocity': 'angular velocity stays between +/- max_angular_velocity',
      'max_linear_acceleration': 'linear acceleration stays between +/- max_linear_acceleration',
      'max_steering_angular_velocity': 'steering angular velocity stays between +/- max_steering_angular_velocity (given in radians per second)'
    },
    default_mpc_components = ['lqr_for_ackermann']
  )
  return kinematic_info



def get_time_discrete_model(use_rk4: bool) -> casadi.Function:
  kinematic_info = get_kinematic_information()
  state = casadi.SX.sym('state', kinematic_info.state_dimension)                         
  control_input = casadi.SX.sym('control_input', kinematic_info.input_dimension) 
  parameters = casadi.SX.sym('parameters', kinematic_info.parameter_dimension)
  state_dot = casadi.SX.zeros(kinematic_info.state_dimension)

  state_dot[0] = state[3]*casadi.cos(state[2])                       # x_dot = linear_velocity * cos(heading_angle)
  state_dot[1] = state[3]*casadi.sin(state[2])                       # y_dot = linear_velocity * sin(heading_angle)
  state_dot[2] = state[3]*casadi.tan(state[4])/parameters[0]         # heading_angle_dot = linear_velocity * tan(steering_angle) / axis_distance
  state_dot[3] = control_input[0]                                    # linear_velocity_dot = linear_acceleration
  state_dot[4] = control_input[1]                                    # steering_angle_dot = steering_angular_velocity
  continuous_ssm = casadi.Function('continuous_ssm', [state, control_input, parameters], [state_dot])

  discrete_ssm = kinematic.get_time_discrete_model(continuous_ssm, use_rk4, kinematic_info)
      
  return discrete_ssm




def add_kinematic_specific_constraints(kinematic_params_as_dict:dict, N:int, state_trajectory:casadi.SX, input_trajectory:casadi.SX, constraints:dict):
  # kinematik information:
  kinematic_info = get_kinematic_information()
  # states:
  x               = state_trajectory[kinematic_info.state_index["x"],:]
  y               = state_trajectory[kinematic_info.state_index["y"],:]
  heading_angle   = state_trajectory[kinematic_info.state_index["heading_angle"],:]
  linear_velocity = state_trajectory[kinematic_info.state_index["linear_velocity"],:]
  steering_angle  = state_trajectory[kinematic_info.state_index["steering_angle"],:]
  # inputs:
  linear_acceleration       = input_trajectory[kinematic_info.input_index["linear_acceleration"],:]
  steering_angular_velocity = input_trajectory[kinematic_info.input_index["steering_angular_velocity"],:]
  # kinematic parameters:
  axis_distance           = kinematic_params_as_dict['axis_distance']
  max_steering_angle      = kinematic_params_as_dict['max_steering_angle']
  max_linear_velocity     = kinematic_params_as_dict['max_linear_velocity']
  max_angular_velocity    = kinematic_params_as_dict['max_angular_velocity']
  max_linear_acceleration = kinematic_params_as_dict['max_linear_acceleration']
  max_steering_angular_velocity = kinematic_params_as_dict['max_steering_angular_velocity']

  g:casadi.SX = constraints['g']
  glb:list = constraints['glb']
  gub:list = constraints['gub']
  labels:list = constraints['labels'] # one (name, k) per row of g, only used for visualization

  # state constraints
  for k in range(1, N+1): # k = 1 ... N
    # steering angles:
    g = casadi.vertcat(g, steering_angle[k])
    glb.append(-max_steering_angle)
    gub.append(max_steering_angle)
    labels.append(("steering_angle", k))
    # linear velocities:
    g = casadi.vertcat(g, linear_velocity[k])
    glb.append(-max_linear_velocity)
    gub.append(max_linear_velocity)
    labels.append(("linear_velocity", k))
    # angular velocities:
    angular_velocity_k = linear_velocity[k] * casadi.tan(steering_angle[k]) / axis_distance # compare with state_dot[2] in get_time_discrete_model
    g = casadi.vertcat(g, angular_velocity_k)
    glb.append(-max_angular_velocity)
    gub.append(max_angular_velocity)
    labels.append(("angular_velocity (= v * tan(steering_angle) / axis_distance)", k))
  
  # input constraints
  for k in range(N): # k = 0 ... N-1
    # linear accelerations
    g = casadi.vertcat(g, linear_acceleration[k])
    glb.append(-max_linear_acceleration)
    gub.append(max_linear_acceleration)
    labels.append(("linear_acceleration", k))
    # steering angular velocities
    g = casadi.vertcat(g, steering_angular_velocity[k])
    glb.append(-max_steering_angular_velocity)
    gub.append(max_steering_angular_velocity)
    labels.append(("steering_angular_velocity", k))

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
  x               = optimal_state_trajectory[kinematic_info.state_index["x"],:]
  y               = optimal_state_trajectory[kinematic_info.state_index["y"],:]
  heading_angle   = optimal_state_trajectory[kinematic_info.state_index["heading_angle"],:]
  linear_velocity = optimal_state_trajectory[kinematic_info.state_index["linear_velocity"],:]
  steering_angle  = optimal_state_trajectory[kinematic_info.state_index["steering_angle"],:]
  # inputs:
  linear_acceleration       = optimal_input_trajectory[kinematic_info.input_index["linear_acceleration"],:]
  steering_angular_velocity = optimal_input_trajectory[kinematic_info.input_index["steering_angular_velocity"],:]
  # kinematic parameters:
  axis_distance           = kinematic_params_as_dict['axis_distance']
  max_steering_angle      = kinematic_params_as_dict['max_steering_angle']
  max_linear_velocity     = kinematic_params_as_dict['max_linear_velocity']
  max_angular_velocity    = kinematic_params_as_dict['max_angular_velocity']
  max_linear_acceleration = kinematic_params_as_dict['max_linear_acceleration']

  # define the cmd_vel message (=return value of the controller plugin)
  # keep in mind, that our own veloctiy smoother will linearly interpolate between the last 2 received cmd_vel messages
  # Therefore you can't return acceleration[0], but typically velocity[1]
  cmd_vel_as_dict = kinematic.TwistAsDict()
  cmd_vel_as_dict.linear_x = linear_velocity[1]
  cmd_vel_as_dict.linear_y = 0.0
  cmd_vel_as_dict.linear_z = 0.0
  cmd_vel_as_dict.angular_x = 0.0
  cmd_vel_as_dict.angular_y = 0.0
  cmd_vel_as_dict.angular_z = linear_velocity[1] * casadi.tan(steering_angle[1]) / axis_distance # compare with state_dot[2] in get_time_discrete_model

  return cmd_vel_as_dict
