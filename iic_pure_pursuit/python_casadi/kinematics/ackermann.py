import casadi as casadi
from . import kinematic

def ackermann_model(use_rk4: bool) -> tuple[casadi.Function, kinematic.KinematicInformation]:
    state_dimension = 4
    control_input_dimension = 2
    parameter_dimension = 1
    # 
    kinematic_info = kinematic.KinematicInformation(
        name="Ackermann (Kinematic Bycicle)",
        state_dimension=state_dimension, 
        input_dimension=control_input_dimension,
        parameter_dimension=parameter_dimension,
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
                'wheel_base': 0
        }
    )
    # continuous-time State Space Model (SSM)
    state = casadi.SX.sym('state', state_dimension)                         
    control_input = casadi.SX.sym('control_input', control_input_dimension) 
    parameters = casadi.SX.sym('parameters', 1)
    state_dot = casadi.SX.zeros(state_dimension)
    state_dot[0] = state[3]*casadi.cos(state[2])
    state_dot[1] = state[3]*casadi.sin(state[2])
    state_dot[2] = state[3]*casadi.tan(control_input[1])/parameters[0]
    state_dot[3] = control_input[0]
    continuous_ssm = casadi.Function('continuous_ssm', [state, control_input, parameters], [state_dot])

    discrete_ssm = kinematic.get_time_discrete_model(continuous_ssm, use_rk4, kinematic_info)
    
    return discrete_ssm, kinematic_info