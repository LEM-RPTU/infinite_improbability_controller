import casadi as casadi
try:
  from . import kinematic # only this works, if I import it into create_mpc_problem.py
except Exception:
  import kinematic # only this works, if I import it into kinematics/kinematic.py


def get_kinematic_information() -> kinematic.KinematicInformation:
  kinematic_info = kinematic.KinematicInformation(
    name="ackermann",
    description="Ackermann model assuming the base_frame is in the middle of the rear wheels (approximated as bicycle model)",
    state_dimension = 4,
    input_dimension = 2,
    parameter_dimension = 5,
    state_index={
      'x': 0, 
      'y': 1, 
      'heading_angle': 2, 
      'linear_velocity': 3},
    input_index={
      'linear_acceleration': 0, 
      'steering_angle': 1
    },
    parameter_index={
      'axis_distance': 0,
      'max_steering_angle': 1,
      'max_linear_velocity': 2,
      'max_angular_velocity': 3,
      'max_linear_acceleration': 4
    },
    parameter_defaults={
      'axis_distance': 0.3,
      'max_steering_angle': 30 * (3.14/180), # 30 degrees in radians
      'max_linear_velocity': 0.7,
      'max_angular_velocity': 0.3,
      'max_linear_acceleration': 0.7
    },
    parameter_description={
      'axis_distance': 'distance between front and rear axis',
      'max_steering_angle': 'steering angle stays between +/- max_steering_angle (given in radians)',
      'max_linear_velocity': 'linear velocity stays between +/- max_linear_velocity',
      'max_angular_velocity': 'angular velocity stays between +/- max_angular_velocity',
      'max_linear_acceleration': 'linear acceleration stays between +/- max_linear_acceleration'
    }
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
  state_dot[2] = state[3]*casadi.tan(control_input[1])/parameters[0] # heading_angle_dot = linear_velocity * tan(steering_angle) / axis_distance
  state_dot[3] = control_input[0]                                    # linear_velocity_dot = linear_acceleration
  continuous_ssm = casadi.Function('continuous_ssm', [state, control_input, parameters], [state_dot])

  discrete_ssm = kinematic.get_time_discrete_model(continuous_ssm, use_rk4, kinematic_info)
      
  return discrete_ssm




def add_kinematic_specific_constraints(kinematic_params_as_dict:dict, N:int, state_trajectory:casadi.SX, input_trajectory:casadi.SX, constraints:dict):
  # kinematik information:
  kinematic_info = get_kinematic_information()
  # states:
  linear_velocities  = state_trajectory[kinematic_info.state_index["linear_velocity"],:]
  # inputs:
  linear_accelerations  = input_trajectory[kinematic_info.input_index["linear_acceleration"],:]
  steering_angles       = input_trajectory[kinematic_info.input_index["steering_angle"],:]
  # kinematic parameters:
  axis_distance           = kinematic_params_as_dict['axis_distance']
  max_steering_angle      = kinematic_params_as_dict['max_steering_angle']
  max_linear_velocity     = kinematic_params_as_dict['max_linear_velocity']
  max_angular_velocity    = kinematic_params_as_dict['max_angular_velocity']
  max_linear_acceleration = kinematic_params_as_dict['max_linear_acceleration']

  g:casadi.SX = constraints['g']
  glb:list = constraints['glb']
  gub:list = constraints['gub']

  # state constraints
  for k in range(1, N+1): # k = 1 ... N
    # steering angles:
    g = casadi.vertcat(g, steering_angles[k])
    glb.append(-max_steering_angle)
    gub.append(max_steering_angle)
    # linear velocities:
    g = casadi.vertcat(g, linear_velocities[k])
    glb.append(-max_linear_velocity)
    gub.append(max_linear_velocity)
  
  # input constraints
  for k in range(N): # k = 0 ... N-1
    # linear accelerations
    g = casadi.vertcat(g, linear_accelerations[k])
    glb.append(-max_linear_acceleration)
    gub.append(max_linear_acceleration)

  # constraints depending on states and inputs
  for k in range(N): # k = 0 ... N-1
    # angular velocities:
    angular_velocity_k = linear_velocities[k] * casadi.tan(steering_angles[k]) / axis_distance # compare with state_dot[2] in get_time_discrete_model
    g = casadi.vertcat(g, angular_velocity_k)
    glb.append(-max_angular_velocity)
    gub.append(max_angular_velocity)
  
  # writing back to the dictionary, because after reassigning (e.g. with 'g = casadi.vertcat(g, ...)') the entry constraints['g'] does not get updated
  constraints['g'] = g
  constraints['glb'] = glb
  constraints['gub'] = gub



# TODO: add kinematics for ackermann, where the base_frame is not in the middle of the rear wheels
#       Alternative: define a general offset between the base frame and the point described by the kinematics (independent of the kinematic type)
#       see: https://dingyan89.medium.com/simple-understanding-of-kinematic-bicycle-model-81cac6420357