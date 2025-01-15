#!/usr/bin/env python3

from casadi import *
from casadi.tools import *
import numpy as np
import yaml
import os
# from ament_index_python.packages import get_package_share_directory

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

# def create_mpc_problem(mpc_cycle_time, consider_dynamic_obstacles, number_dym_obstacles, scaling_ellipse_ref, d_min, use_rk4, use_max_cpu_time, length_prediction_horizon, state_const_tolerance, desired_velocity, max_linear_velocity,
#                        max_angular_velocity, max_linear_acceleration, max_angular_acceleration, w_pos, w_lin_vel, w_lin_acc, w_ang_acc, w_radius, w_scaling, w_soft_constraint_tol_so, w_avoid_getting_stuck,
#                        consider_static_obstacles, number_static_obst, d_min_to_static_obstacles):
def create_mpc_problem():

    ## Parameters you have to set here
    use_rk4 = True
    use_max_cpu_time = True
    max_cpu_time = 450e-3 # used to be calculated as 90% of mpc_cycle_time, but max_cpu_time has to be a known value already while running this code
    length_prediction_horizon = 15
    
    ## ROS parameter -------------------------------------------------------------------------------------------------------------------------------
    mpc_cycle_time              = SX.sym("mpc_cycle_time")
    state_const_tolerance       = SX.sym("state_const_tolerance")
    desired_velocity            = SX.sym("desired_velocity")
    max_linear_velocity         = SX.sym("max_linear_velocity")
    max_angular_velocity        = SX.sym("max_angular_velocity")
    max_linear_acceleration     = SX.sym("max_linear_acceleration")
    max_angular_acceleration    = SX.sym("max_angular_acceleration")
    w_pos                       = SX.sym("w_pos")
    w_lin_vel                   = SX.sym("w_lin_vel")
    w_lin_acc                   = SX.sym("w_lin_acc")
    w_ang_acc                   = SX.sym("w_ang_acc")
    w_radius                    = SX.sym("w_radius")
    w_avoid_getting_stuck       = SX.sym("w_avoid_getting_stuck")
    ros2_params = vertcat(
        mpc_cycle_time,
        state_const_tolerance,
        desired_velocity,
        max_linear_velocity,
        max_angular_velocity,
        max_linear_acceleration,
        max_angular_acceleration,
        w_pos,
        w_lin_vel,
        w_lin_acc,
        w_ang_acc,
        w_radius,
        w_avoid_getting_stuck,
    )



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
    cycle_time = SX.sym('cycle_time')
    if(use_rk4): # runge kutta 4
        k1 = continuous_ssm(state_k                      , control_input_k)
        k2 = continuous_ssm(state_k + (cycle_time/2) * k1, control_input_k)
        k3 = continuous_ssm(state_k + (cycle_time/2) * k2, control_input_k)
        k4 = continuous_ssm(state_k +  cycle_time    * k3, control_input_k)
        state_kp1 = state_k + (cycle_time/6) * (k1 + 2*k2 + 2*k3 + k4)
    else: # euler method
        state_kp1 = state_k + cycle_time * continuous_ssm(state_k, control_input_k)
    discrete_ssm = Function('discrete_ssm', [state_k, control_input_k, cycle_time], [state_kp1])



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

    # regarding dynamic obstacles (do):
    # do_positions = [] # structure: do_positions[dynamic_obstacle_number][k] is a 2x1 casadi.SX with x and y position of obstacle estimation
    # do_rotation_matrices = []
    # do_eig_values = []
    # do_positions_2D = SX.sym('unused_name', 2, 0) # structure: same as above, but all stacked horizontally in one large 2-dimensional casadi.SX
    # do_rotation_matrices_2D = SX.sym('unused_name', 2, 0)
    # do_eig_values_2D = SX.sym('unused_name', 2, 0)
    # for do_num in range(number_dym_obstacles):
    #     p_of_one_do = []
    #     r_of_one_do = []
    #     e_of_one_do = []
    #     for k in range(N+1): # k = 0 ... N
    #         p = SX.sym('do_position_'+str(do_num)+'_'+str(k), 2, 1)
    #         r = SX.sym('do_rotation_matrix_'+str(do_num)+'_'+str(k), 2, 2)
    #         e = SX.sym('do_eigen_values_'+str(do_num)+'_'+str(k), 2, 1)
    #         p_of_one_do.append(p)
    #         r_of_one_do.append(r)
    #         e_of_one_do.append(e)
    #         do_positions_2D = horzcat(do_positions_2D, p)
    #         do_rotation_matrices_2D = horzcat(do_rotation_matrices_2D, r)
    #         do_eig_values_2D = horzcat(do_eig_values_2D, e)
    #     do_positions.append(p_of_one_do)
    #     do_rotation_matrices.append(r_of_one_do)
    #     do_eig_values.append(e_of_one_do)
    # scaling_ellipse = SX.sym('scaling_ellipse') # scaling factor s of the forecast region (which has the form of an ellipse)
    # soft_constraint_tol_so = SX.sym('soft_constraint_tol_so')
    w_k = SX.sym('w_k', 1, N+1)

    # so_positions = SX.sym('so_positions', 2, number_static_obst)

    initial_state = states[:, 0]
    states_except_initial = states[:, 1:]
    opt_var = vertcat(reshape_to_n_columns(states_except_initial, 1),
                      reshape_to_n_columns(control_inputs, 1),)
                    #   scaling_ellipse,
                    #   soft_constraint_tol_so)
    param = vertcat(initial_state,
                    reshape_to_n_columns(reference_points, 1),
                    # reshape_to_n_columns(do_positions_2D, 1),
                    # reshape_to_n_columns(do_rotation_matrices_2D, 1),
                    # reshape_to_n_columns(do_eig_values_2D, 1),
                    reshape_to_n_columns(w_k, 1),
                    # reshape_to_n_columns(so_positions, 1),
                    ros2_params)



    ## constraints ---------------------------------------------------------------------------------------------------------------------------------
    g = SX.sym('unused_name', 0, 1)
    glb = []
    gub = []
    my_inf = 1e12 # later try if glb and gub can be changed to numpy arrays, so that I can use np.inf

    def limit_abs_value(value, max_value, g, glb, gub):
        # make sure, that 'value' is a column vector
        if(value.size()[1] > 1):
            if(value.size()[0] == 1):
                value = value.T
            else:
                raise Exception("The input 'value' of limit_abs_value() has to be a (row or column) vector, but can't be a matrix.")
        # adapt 'max_value' to type and dimension of 'value'
        if(type(max_value)==float):
            max_value = SX(max_value)
        dim_val = value.size()[0]
        dim_max_val = max_value.size()[0]
        if(dim_val == dim_max_val):
            pass
        elif(dim_max_val == 1):
            max_value = SX.ones(dim_val) * max_value
        # lower limit (-max_value < value):
        g = vertcat(g, value + max_value)
        for n in range(dim_val):
            glb.append(0.0)
            gub.append(my_inf)
        # upper limit (value < max_value):
        g = vertcat(g, value - max_value)
        for n in range(dim_val):
            glb.append(-my_inf)
            gub.append(0.0)
        return g

    # state equation
    for k in range(N): # k = 0 ... N-1
        state_error = states[:,(k+1)] - discrete_ssm(states[:,k], control_inputs[:,k], mpc_cycle_time)
        # g = vertcat(g, state_error)
        # for n in range(state_dim):
        #     glb.append(-state_const_tolerance)
        #     gub.append(state_const_tolerance)
        g = limit_abs_value(value=state_error, max_value=state_const_tolerance, g=g, glb=glb, gub=gub)

    # max velocity and acceleration
    # for k in range(1, N+1): # k = 1 ... N
    #     g = vertcat(g, linear_velocities[k])
    #     glb.append(-max_linear_velocity)
    #     gub.append(max_linear_velocity)
    #     g = vertcat(g, angular_velocities[k])
    #     glb.append(-max_angular_velocity)
    #     gub.append(max_angular_velocity)
    g = limit_abs_value(value=linear_velocities[1:], max_value=max_linear_velocity, g=g, glb=glb, gub=gub)
    g = limit_abs_value(value=angular_velocities[1:], max_value=max_angular_velocity, g=g, glb=glb, gub=gub)
    # for k in range(N): # k = 0 ... N-1
    #     g = vertcat(g, linear_accelerations[k])
    #     glb.append(-max_linear_acceleration)
    #     gub.append(max_linear_acceleration)
    #     g = vertcat(g, angular_accelerations[k])
    #     glb.append(-max_angular_acceleration)
    #     gub.append(max_angular_acceleration)
    g = limit_abs_value(value=linear_accelerations, max_value=max_linear_acceleration, g=g, glb=glb, gub=gub)
    g = limit_abs_value(value=angular_accelerations, max_value=max_angular_acceleration, g=g, glb=glb, gub=gub)

    # forecast regions of dynamic obstacles
    # if(consider_dynamic_obstacles):
    #     for obst_num in range(number_dym_obstacles):
    #         for k in range(1, N+1): # k = 1 ... N
    #             M1 = diag(horzcat(1/(sqrt(do_eig_values[obst_num][k][0])*scaling_ellipse+d_min)**2,
    #                             1/(sqrt(do_eig_values[obst_num][k][1])*scaling_ellipse+d_min)**2))
    #             M0 = do_rotation_matrices[obst_num][k] @ M1 @ (do_rotation_matrices[obst_num][k].T)
    #             v = positions[:,k] - do_positions[obst_num][k]
    #             g = vertcat(g, (v.T) @ M0 @ v )
    #             glb.append(1.0)
    #             gub.append(1e12) # inf
    #             # TODO: is it possible to express glb and gub as numpy-arrays to use +/-np.inf for unused bounds?
    #             # TODO: use the centre of the bot instead of 'positions', which needs to be expressed using 'positions', 'heading_angle' and an offset (given in the forward driving direction)
    
    # static obstacles (based on lidar)
    # if(consider_static_obstacles):
    #     # otherwise the parameter 'so_positions' is given to the solver (with meaningless values) and simply not used
    #     for k in range(1, N+1, 3): # k = 1, 4, 7, ... N
    #         for so_number in range(0, number_static_obst, 4): # so_number = 0, 4, 8, ... number_static_obst
    #             so = so_positions[:, so_number]
    #             p = positions[:, k]
    #             dist = sqrt( (p[0]-so[0])**2 + (p[1]-so[1])**2 )
    #             g = vertcat(g, dist + soft_constraint_tol_so) # TODO: use soft constraints here
    #             glb.append(d_min_to_static_obstacles)
    #             gub.append(1e12) # inf



    ## cost function -------------------------------------------------------------------------------------------------------------------------------
    cost = SX.zeros(1)

    # standard formulation
    ref_states = vertcat(reference_points, SX.zeros(1, N+1), desired_velocity*SX.ones(1, N+1), SX.zeros(1, N+1))
    def Q(k):
        # q = diag(SX([w_pos, w_pos, 0, w_lin_vel, 0]))
        q = diag(vertcat(w_pos, w_pos, 0, w_lin_vel, 0))
        q[0,0] *= w_k[k]
        q[1,1] *= w_k[k]
        return q
    # R = diag(SX([w_lin_acc, w_ang_acc]))
    R = diag(vertcat(w_lin_acc, w_ang_acc))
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

    # scaling factor of ellipse (of combined forecast regions of dynamic obstacles)
    # cost += N * w_scaling * (scaling_ellipse - scaling_ellipse_ref)**2

    # soft constraints for static obstacles
    # cost += N * w_soft_constraint_tol_so * (soft_constraint_tol_so)**2

    # avoid problem of getting stuck, if the reference position for k=1 is to the side of the robot at a 90° angle to heading angle. In that case,
    # the robot would consider not moving until k=1 to be the best option, since it can't drive sideways.
    direction_vector_to_x_ref_k1 = reference_points[:,1] - positions[:,0]
    direction_vector_abs = sqrt( direction_vector_to_x_ref_k1[0]**2 + direction_vector_to_x_ref_k1[1]**2 )
    direction_vector_normed = direction_vector_to_x_ref_k1 / direction_vector_abs
    heading_vector_normed = vertcat(cos(heading_angles[0]), sin(heading_angles[0]))
    cos_angle_between_vec = dot(direction_vector_normed, heading_vector_normed)
    cost += w_avoid_getting_stuck * N * 1/(2.0*cos_angle_between_vec**2 + 0.1*fabs(angular_velocities[1]) + 1e-6)**2
    # TODO: This could cause problems, if I deviade from the reference to move around a forecast region. Then the MPC would be also forced to rotate, which doesn't make much sense. I should add + fabs(linear_velocities[0]) in the denominator. Alternative: set w_avoid_getting_stuck to 0, if none of the first few references is a waypoint.

    # penalty on driving backward
    # TODO



    ## define opimization problem -----------------------------------------------------------------------------------------------------------------
    nlp = {'x':opt_var, 'f':cost, 'g':g, 'p': param}
    opts = {'print_time': 0,
            'ipopt': {'max_iter': 2000,
                      'print_level': 0,
                      'print_timing_statistics': 'no'}}
    if(use_max_cpu_time):
        # opts['ipopt']['max_cpu_time'] = 0.9*mpc_cycle_time
        opts['ipopt']['max_cpu_time'] = max_cpu_time
    solver = nlpsol("solver", "ipopt", nlp, opts)



    ## function, that calls solver------------------------------------------------------------------------------------------------------------------
    initial_state_in = MX.sym('initial_state_in', state_dim)
    reference_points_in = MX.sym('reference_points_in', 2, N+1)
    states_ig = MX.sym('states_ig', state_dim, N+1)
    states_except_initial_ig = states_ig[:, 1:]
    control_inputs_ig = MX.sym('control_inputs_ig', control_input_dim, N)
    # do_positions_2D_in = MX.sym('unused_name', 2, 0)
    # do_rotation_matrices_2D_in = MX.sym('unused_name', 2, 0)
    # do_eig_values_2D_in = MX.sym('unused_name', 2, 0)
    # for do_num in range(number_dym_obstacles):
    #     for k in range(N+1): # k = 0 ... N
    #         p_in = MX.sym('do_position_'+str(do_num)+'_'+str(k)+'_in', 2, 1)
    #         r_in = MX.sym('do_rotation_matrix_'+str(do_num)+'_'+str(k)+'_in', 2, 2)
    #         e_in = MX.sym('do_eigen_values_'+str(do_num)+'_'+str(k)+'_in', 2, 1)
    #         do_positions_2D_in = horzcat(do_positions_2D_in, p_in)
    #         do_rotation_matrices_2D_in = horzcat(do_rotation_matrices_2D_in, r_in)
    #         do_eig_values_2D_in = horzcat(do_eig_values_2D_in, e_in)
    w_k_in = MX.sym('w_k_in', 1, N+1)
    # so_positions_in = MX.sym('so_positions_in', 2, number_static_obst)
    ros2_params_in = MX.sym("ros2_params_in", ros2_params.size())

    init_guess = vertcat(reshape_to_n_columns(states_except_initial_ig, 1),
                         reshape_to_n_columns(control_inputs_ig, 1),)
                        #  scaling_ellipse_ref,
                        #  MX(0.0))
    param_in = vertcat(initial_state_in,
                       reshape_to_n_columns(reference_points_in, 1),
                    #    reshape_to_n_columns(do_positions_2D_in, 1),
                    #    reshape_to_n_columns(do_rotation_matrices_2D_in, 1),
                    #    reshape_to_n_columns(do_eig_values_2D_in, 1),
                       reshape_to_n_columns(w_k_in, 1),
                    #    reshape_to_n_columns(so_positions_in, 1),
                       ros2_params_in)
    

    sym_result = solver(x0=init_guess, lbg=glb, ubg=gub, p=param_in)
    sym_opt = sym_result["x"]

    # first_entry_control_input = state_dim*N
    # entry_scaling_ellipse = first_entry_control_input + control_input_dim * N
    # opt_states_except_initial = reshape_to_n_rows(sym_opt[ 0 : first_entry_control_input ], state_dim)
    # opt_states = horzcat(initial_state_in, opt_states_except_initial)
    # opt_control_inputs = reshape_to_n_rows(sym_opt[ first_entry_control_input : entry_scaling_ellipse], control_input_dim)
    # # opt_scaling_ellipse = sym_opt[entry_scaling_ellipse]
    # # opt_soft_constraint_tol_so = sym_opt[entry_scaling_ellipse + 1]
    # next_states_ig = horzcat(opt_states[:, 1:], opt_states[:, -1]) # shift result to get initial guess of next cycle
    # next_control_inputs_ig = horzcat(opt_control_inputs[:, 1:], opt_control_inputs[:, -1])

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
    

    # mpc_cycle_func = Function('mpc_cycle_func',
    #                           [initial_state_in, reference_points_in, states_ig, control_inputs_ig, w_k_in, so_positions_in],
    #                           [opt_control_inputs, opt_states, opt_scaling_ellipse, opt_soft_constraint_tol_so, next_states_ig, next_control_inputs_ig])
    mpc_cycle_func = Function('mpc_cycle_func',
                              [initial_state_in, reference_points_in, states_ig, control_inputs_ig, w_k_in, ros2_params_in],
                              [opt_control_inputs, opt_states, next_states_ig, next_control_inputs_ig])
    # mpc_cycle_func.save(os.path.join(os.path.expanduser("~"), "mympc.casadi"))
    # mpc_cycle_func.save(os.path.join(get_package_share_directory("iic_pure_pursuit"), "mpc_problem.casadi"))
    directory_of_this_file = os.path.dirname(__file__)
    casadi_file_path = os.path.join(directory_of_this_file, "..", "config", "mpc_problem.casadi")
    mpc_cycle_func.save(casadi_file_path)
    print(f"Saved casadi-file to {casadi_file_path}")
    return mpc_cycle_func




create_mpc_problem()