import casadi as casadi
from . import kinematic

def differential_drive_model(use_rk4: bool) -> tuple[casadi.Function, kinematic.KinematicInformation]:
    state_dimension = 5
    control_input_dimension = 2
    parameter_dimension = 0
    # 
    kinematic_info = kinematic.KinematicInformation(
        name="Differential Drive",
        sample_time = None,
        state_dimension=state_dimension, 
        input_dimension=control_input_dimension,
        parameter_dimension=parameter_dimension,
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
        parameter_index={}
    )
    # continuous-time State Space Model (SSM)
    state = casadi.SX.sym('state', state_dimension)                         
    control_input = casadi.SX.sym('control_input', control_input_dimension) 
    state_dot = casadi.SX.zeros(state_dimension)
    state_dot[0] = casadi.cos(state[2])*state[3]
    state_dot[1] = casadi.sin(state[2])*state[3]
    state_dot[2] = state[4]
    state_dot[3] = control_input[0]
    state_dot[4] = control_input[1]
    continuous_ssm = casadi.Function('continuous_ssm', [state, control_input], [state_dot])

    # discrete-time State Space Model (SSM)
    state_k = casadi.SX.sym('state_k', state_dimension)
    control_input_k = casadi.SX.sym('control_input_k', 2)
    parameters = casadi.SX.sym('control_input_k', 0)
    sample_rate = casadi.SX.sym('sample_rate', 1)
    if(use_rk4): # runge kutta 4
        k1 = continuous_ssm(state_k                          , control_input_k)
        k2 = continuous_ssm(state_k + (sample_rate/2) * k1, control_input_k)
        k3 = continuous_ssm(state_k + (sample_rate/2) * k2, control_input_k)
        k4 = continuous_ssm(state_k +  sample_rate    * k3, control_input_k)
        state_kp1 = state_k + (sample_rate/6) * (k1 + 2*k2 + 2*k3 + k4)
    else: # euler method
        state_kp1 = state_k + sample_rate * continuous_ssm(state_k, control_input_k)
    discrete_ssm = casadi.Function('discrete_ssm', [state_k, control_input_k, sample_rate, parameters], [state_kp1])
    return discrete_ssm, kinematic_info