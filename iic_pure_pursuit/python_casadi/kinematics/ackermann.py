import casadi as casadi
from . import kinematic

def ackermann_model(use_rk4: bool, mpc_cycle_time: float) -> tuple[casadi.Function, kinematic.KinematicInformation]:
    state_dimension = 4
    control_input_dimension = 2
    parameter_dimension = 1
    # 
    kinematic_info = kinematic.KinematicInformation(
        name="Ackermann (Kinematic Bycicle)",
        sample_time = mpc_cycle_time,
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

    # discrete-time State Space Model (SSM)
    state_k = casadi.SX.sym('state_k', state_dimension)
    control_input_k = casadi.SX.sym('control_input_k', control_input_dimension)
    parameters = casadi.SX.sym('parameters', 1)
    if(use_rk4): # runge kutta 4
        k1 = continuous_ssm(state_k                          , control_input_k, parameters)
        k2 = continuous_ssm(state_k + (mpc_cycle_time/2) * k1, control_input_k, parameters)
        k3 = continuous_ssm(state_k + (mpc_cycle_time/2) * k2, control_input_k, parameters)
        k4 = continuous_ssm(state_k +  mpc_cycle_time    * k3, control_input_k, parameters)
        state_kp1 = state_k + (mpc_cycle_time/6) * (k1 + 2*k2 + 2*k3 + k4)
    else: # euler method
        state_kp1 = state_k + mpc_cycle_time * continuous_ssm(state_k, control_input_k, parameters)
    discrete_ssm = casadi.Function('discrete_ssm', [state_k, control_input_k, parameters], [state_kp1])
    return discrete_ssm, kinematic_info