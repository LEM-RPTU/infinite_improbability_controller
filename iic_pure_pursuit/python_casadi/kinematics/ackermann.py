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
    parameter_dimension=1,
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
      'axis_distance': 0
    },
    parameter_defaults={
      'axis_distance': 0.3
    },
    parameter_description={
      'axis_distance': 'distance between front and rear axles'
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
  state_dot[2] = state[3]*casadi.tan(control_input[1])/parameters[0] # heading_angle_dot = linear_velocity * tan(steering_angle) / wheel_base
  state_dot[3] = control_input[0]                                    # linear_velocity_dot = linear_acceleration
  continuous_ssm = casadi.Function('continuous_ssm', [state, control_input, parameters], [state_dot])

  discrete_ssm = kinematic.get_time_discrete_model(continuous_ssm, use_rk4, kinematic_info)
      
  return discrete_ssm

# TODO: add kinematics for ackermann, where the base_frame is not in the middle of the rear wheels
#       Alternative: define a general offset between the base frame and the point described by the kinematics (independent of the kinematic type)
#       see: https://dingyan89.medium.com/simple-understanding-of-kinematic-bicycle-model-81cac6420357