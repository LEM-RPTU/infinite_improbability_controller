#!/usr/bin/env python3

from casadi import *
from casadi.tools import *
import numpy as np
import yaml
import os
import sys
import argparse

# attention: indexing of SX like in numpy (not like in casadi with matlab) [firstEntry : (lastEntry+1)]
# common function for casadi: vertcat, horzcat, reshape, transpose, .size, SX.ones, SX.zeros, SX.eye, diag(SX([3, 5])), operator @ for matrix multiplication
# see https://web.casadi.org/docs/#list-of-operations and https://web.casadi.org/docs/#arithmetic-operations

def reshape_to_n_columns(casadi_sx, number_col):
    size = casadi_sx.size()
    num_elements = size[0] * size[1]
    number_row = num_elements // number_col
    return reshape(casadi_sx, number_row, number_col)
def reshape_to_n_rows(casadi_sx, number_row):
    size = casadi_sx.size()
    num_elements = size[0] * size[1]
    number_col = num_elements // number_row
    return reshape(casadi_sx, number_row, number_col)



def create_mpc_problem(mpc_cycle_time, use_rk4, use_max_cpu_time, length_prediction_horizon, state_const_tolerance, max_linear_velocity,
                       max_angular_velocity, max_linear_acceleration, max_angular_acceleration, w_pos, w_lin_vel, w_lin_acc, w_ang_acc, w_radius, w_avoid_getting_stuck, output_file):

    ## define state space model --------------------------------------------------------------------------------------------------------------------

    # continuous
    state_dim = 5
    control_input_dim = 2
    state = SX.sym('state', state_dim)                          # [x, y, heading_angle, linear_velocity, angular_velocity]
    control_input = SX.sym('control_input', control_input_dim)  # [linear_acceleration, angular_acceleration]
    state_dot = SX.zeros(state_dim)
    state_dot[0] = cos(state[2])*state[3]
    state_dot[1] = sin(state[2])*state[3]
    state_dot[2] = state[4]
    state_dot[3] = control_input[0]
    state_dot[4] = control_input[1]
    continuous_ssm = Function('continuous_ssm', [state, control_input], [state_dot])

    # discrete
    state_k = SX.sym('state_k', state_dim)
    control_input_k = SX.sym('control_input_k', 2)
    if(use_rk4): # runge kutta 4
        k1 = continuous_ssm(state_k                          , control_input_k)
        k2 = continuous_ssm(state_k + (mpc_cycle_time/2) * k1, control_input_k)
        k3 = continuous_ssm(state_k + (mpc_cycle_time/2) * k2, control_input_k)
        k4 = continuous_ssm(state_k +  mpc_cycle_time    * k3, control_input_k)
        state_kp1 = state_k + (mpc_cycle_time/6) * (k1 + 2*k2 + 2*k3 + k4)
    else: # euler method
        state_kp1 = state_k + mpc_cycle_time * continuous_ssm(state_k, control_input_k)
    discrete_ssm = Function('discrete_ssm', [state_k, control_input_k], [state_kp1])



    ## define optimization variables and parameters ------------------------------------------------------------------------------------------------
    # for all variables, the column-index corresponds to k (even if k=0 is not used)
    N = length_prediction_horizon
    positions = SX.sym('positions', 2, N+1)
    heading_angles = SX.sym('heading_angles', 1, N+1)
    linear_velocities = SX.sym('linear_velocities', 1, N+1)
    angular_velocities = SX.sym('angular_velocities', 1, N+1)
    states = vertcat(positions, heading_angles, linear_velocities, angular_velocities) # for k = 0 ... N

    linear_accelerations = SX.sym('linear_accelerations', 1, N)
    angular_accelerations = SX.sym('angular_accelerations', 1, N)
    control_inputs = vertcat(linear_accelerations, angular_accelerations) # for k = 0 ... N-1

    reference_points = SX.sym('reference_points', 2, N+1) # for k = 0 ... N
    reference_velocities = SX.sym('reference_velocities', 1, N+1) # for k = 0 ... N

    w_k = SX.sym('w_k', 1, N+1)

    initial_state = states[:, 0]
    states_except_initial = states[:, 1:]
    opt_var = vertcat(reshape_to_n_columns(states_except_initial, 1),
                      reshape_to_n_columns(control_inputs, 1),)
    param = vertcat(initial_state,
                    reshape_to_n_columns(reference_points, 1),
                    reshape_to_n_columns(reference_velocities, 1),
                    reshape_to_n_columns(w_k, 1))



    ## constraints ---------------------------------------------------------------------------------------------------------------------------------
    g = SX.sym('unnused_name', 0, 1)
    glb = []
    gub = []

    # state equation
    for k in range(N): # k = 0 ... N-1
        g = vertcat(g, states[:,(k+1)] - discrete_ssm(states[:,k], control_inputs[:,k]))
        for n in range(state_dim):
            glb.append(-state_const_tolerance)
            gub.append(state_const_tolerance)

    # max velocity and acceleration
    for k in range(1, N+1): # k = 1 ... N
        g = vertcat(g, linear_velocities[k])
        glb.append(-max_linear_velocity)
        gub.append(max_linear_velocity)
        g = vertcat(g, angular_velocities[k])
        glb.append(-max_angular_velocity)
        gub.append(max_angular_velocity)
    for k in range(N): # k = 0 ... N-1
        g = vertcat(g, linear_accelerations[k])
        glb.append(-max_linear_acceleration)
        gub.append(max_linear_acceleration)
        g = vertcat(g, angular_accelerations[k])
        glb.append(-max_angular_acceleration)
        gub.append(max_angular_acceleration)




    ## cost function -------------------------------------------------------------------------------------------------------------------------------
    cost = SX.zeros(1)

    # standard formulation
    ref_states = vertcat(reference_points, SX.zeros(1, N+1), reference_velocities, SX.zeros(1, N+1))
    def Q(k):
        q = diag(SX([w_pos, w_pos, 0, w_lin_vel, 0]))
        q[0,0] *= w_k[k]
        q[1,1] *= w_k[k]
        return q
    R = diag(SX([w_lin_acc, w_ang_acc]))
    S = Q(N)
    cost += control_inputs[:,0].T @ R @ control_inputs[:,0] # states[:,0] is a const -> no reason to include in optimization
    for k in range(1, N): # k = 1 ... N-1
        cost += ((states[:,k]-ref_states[:,k]).T @ Q(k) @ (states[:,k]-ref_states[:,k]) +
                control_inputs[:,k].T @ R @ control_inputs[:,k])
    cost += (states[:,N]-ref_states[:,N]).T @ S @ (states[:,N]-ref_states[:,N])

    # penatly on small turning radius
    for k in range(1, N+1): # k = 1 ... N
        # turning radius is lin_vel / ang_vel
        # want a panelty on 1/radius (and I may not devide by 0)
        cost += w_radius * (angular_velocities[k]**2) / (linear_velocities[k]**2 +1e-3)  # This implementation of it prevents the robot from turning without moving forward. Is that good?

    # avoid problem of getting stuck, if the reference position for k=1 is to the side of the robot at a 90° angle to heading angle. In that case,
    # the robot would consider not moving until k=1 to be the best option, since it can't drive sideways.
    direction_vector_to_x_ref_k1 = reference_points[:,1] - positions[:,0]
    direction_vector_abs = sqrt( direction_vector_to_x_ref_k1[0]**2 + direction_vector_to_x_ref_k1[1]**2 )
    direction_vector_normed = direction_vector_to_x_ref_k1 / direction_vector_abs
    heading_vector_normed = vertcat(cos(heading_angles[0]), sin(heading_angles[0]))
    cos_angle_between_vec = dot(direction_vector_normed, heading_vector_normed)
    cost += w_avoid_getting_stuck * N * 1/(2.0*cos_angle_between_vec**2 + 0.1*fabs(angular_velocities[1]) + 1e-6)**2
    # TODO: This could cause problems, if I deviade from the reference to move around a forecast region. Then the MPC would be also forced to rotate, which doesn't make much sense. I should add + fabs(linear_velocities[0]) in the denominator. Alternative: set w_avoid_getting_stuck to 0, if none of the first few references is a waypoint.

    # TODO: penalty on driving backward



    ## define opimization problem -----------------------------------------------------------------------------------------------------------------
    nlp = {'x':opt_var, 'f':cost, 'g':g, 'p': param}
    opts = {'print_time': 0,
            'ipopt': {'max_iter': 2000,
                      'print_level': 0,
                      'print_timing_statistics': 'no'}}
    if(use_max_cpu_time):
        opts['ipopt']['max_cpu_time'] = 0.9*mpc_cycle_time
    solver = nlpsol("solver", "ipopt", nlp, opts)



    ## function, that calls solver------------------------------------------------------------------------------------------------------------------
    # nomenclature: '_in' are inputs to the mpc_cycle_func; '_ig' is the initial guess; 'opt_' is optimal (result of optimization)
    initial_state_in = MX.sym('initial_state_in', state_dim)
    reference_points_in = MX.sym('reference_points_in', 2, N+1)
    reference_velocity_in = MX.sym('reference_velocity_in', 1, N+1)
    states_ig = MX.sym('states_ig', state_dim, N+1)
    states_except_initial_ig = states_ig[:, 1:]
    control_inputs_ig = MX.sym('control_inputs_ig', control_input_dim, N)
    w_k_in = MX.sym('w_k_in', 1, N+1)

    init_guess = vertcat(reshape_to_n_columns(states_except_initial_ig, 1),
                         reshape_to_n_columns(control_inputs_ig, 1),)
    param_in = vertcat(initial_state_in,
                       reshape_to_n_columns(reference_points_in, 1),
                       reshape_to_n_columns(reference_velocity_in, 1),
                       reshape_to_n_columns(w_k_in, 1))
    
    # sybolicly call the solver
    sym_result = solver(x0=init_guess, lbg=glb, ubg=gub, p=param_in)
    sym_opt = sym_result["x"]

    # seperating the result from casadi into its parts (has to be done in the same order as 'opt_var' was constructed)
    def take_from_beginning_of_result_and_reshape_to_column_major_matrix(sym_opt, size):
        number_entries = size[0] * size[1]
        return_vector = sym_opt[0:number_entries]
        rest_of_sym_opt = sym_opt[number_entries:]
        return_matrix = reshape(return_vector, size[0], size[1])
        return (return_matrix, rest_of_sym_opt)
    opt_states_except_initial, sym_opt = take_from_beginning_of_result_and_reshape_to_column_major_matrix(sym_opt, states_except_initial.size())
    opt_control_inputs, sym_opt        = take_from_beginning_of_result_and_reshape_to_column_major_matrix(sym_opt, control_inputs.size())
    rest_size_of_sym_opt = sym_opt.size()[0]
    if(rest_size_of_sym_opt != 0):
        raise Exception("After seperating 'sym_opt' into its components, the has to be nothing left in 'sym_opt'")
    opt_states = horzcat(initial_state_in, opt_states_except_initial)

    # create initial guess for next cycle
    next_states_ig = horzcat(opt_states[:, 1:], opt_states[:, -1]) # shift result to get initial guess of next cycle
    next_control_inputs_ig = horzcat(opt_control_inputs[:, 1:], opt_control_inputs[:, -1])
    # next_control_inputs_ig = horzcat(opt_control_inputs[:, 1:], MX.zeros(2,1)) # shift result to get initial guess of next cycle
    # next_states_ig = horzcat(opt_states[:, 1:], discrete_ssm(opt_states[:, -1], MX.zeros(2,1)))
    
    # create casadi function
    mpc_cycle_func = Function('mpc_cycle_func',
                              [initial_state_in, reference_points_in, reference_velocity_in, states_ig, control_inputs_ig, w_k_in],
                              [opt_control_inputs, opt_states, next_states_ig, next_control_inputs_ig])
    
    # serialize casadi function
    directory = os.path.dirname(os.path.realpath(__file__))
    mpc_cycle_func.save(os.path.join(directory, output_file + ".casadi"))

    return mpc_cycle_func




if __name__ == "__main__":

    arg_parser = argparse.ArgumentParser()
    arg_parser.add_argument("--mpc_cycle_time",           type=float, default=0.5)
    arg_parser.add_argument("--use_rk4",                  action="store_true") # just type=bool doesn't work. It always returns True!
    arg_parser.add_argument("--use_max_cpu_time",         action="store_true")
    arg_parser.add_argument("--length_prediction_horizon",type=int, default=15)
    arg_parser.add_argument("--state_const_tolerance",    type=float, default=1e-3)
    arg_parser.add_argument("--max_linear_velocity",      type=float, default=1.0)
    arg_parser.add_argument("--max_angular_velocity",     type=float, default=1.0)
    arg_parser.add_argument("--max_linear_acceleration",  type=float, default=1.0)
    arg_parser.add_argument("--max_angular_acceleration", type=float, default=1.0)
    arg_parser.add_argument("--w_pos",                    type=float, default=1.0)
    arg_parser.add_argument("--w_lin_vel",                type=float, default=1.0)
    arg_parser.add_argument("--w_lin_acc",                type=float, default=1.0)
    arg_parser.add_argument("--w_ang_acc",                type=float, default=1.0)
    arg_parser.add_argument("--w_radius",                 type=float, default=1.0)
    arg_parser.add_argument("--w_avoid_getting_stuck",    type=float, default=1.0)
    arg_parser.add_argument("--output_file",              type=str, default="pure_pursuit")
    args = arg_parser.parse_args()

    create_mpc_problem(
        mpc_cycle_time            = args.mpc_cycle_time,
        use_rk4                   = args.use_rk4,
        use_max_cpu_time          = args.use_max_cpu_time,
        length_prediction_horizon = args.length_prediction_horizon,
        state_const_tolerance     = args.state_const_tolerance,
        max_linear_velocity       = args.max_linear_velocity,
        max_angular_velocity      = args.max_angular_velocity,
        max_linear_acceleration   = args.max_linear_acceleration,
        max_angular_acceleration  = args.max_angular_acceleration,
        w_pos                     = args.w_pos,
        w_lin_vel                 = args.w_lin_vel,
        w_lin_acc                 = args.w_lin_acc,
        w_ang_acc                 = args.w_ang_acc,
        w_radius                  = args.w_radius,
        w_avoid_getting_stuck     = args.w_avoid_getting_stuck,
        output_file               = args.output_file
    )