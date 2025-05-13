#!/usr/bin/env python3

import casadi
import json
from dataclasses import asdict
import os
import argparse
import importlib
import casadi_utility
import kinematics.kinematic


# attention: indexing of SX like in numpy (not like in casadi with matlab) [firstEntry : (lastEntry+1)]
# common function for casadi: vertcat, horzcat, reshape, transpose, .size, SX.ones, SX.zeros, SX.eye, diag(SX([3, 5])), operator @ for matrix multiplication
# see https://web.casadi.org/docs/#list-of-operations and https://web.casadi.org/docs/#arithmetic-operations


def create_mpc_problem(mpc_cycle_time, use_rk4, use_max_cpu_time, length_prediction_horizon, state_const_tolerance, max_linear_velocity,
                       max_angular_velocity, max_linear_acceleration, max_angular_acceleration, w_pos, w_heading, w_lin_vel, w_lin_acc, w_ang_acc, 
                       w_radius, w_avoid_getting_stuck, w_slag_static_obstacles, mpc_file_name, kinematic_file_name,
                       max_number_obstacles:int, max_number_verteces_per_obstacles:int, sigmoid_scaling_const, kinematic_type:str):

    # -------------System related-------------
    # x_{k+i+1} = f(x_{k+i}, u_{k+i}, p) 
    # states x_k \in R^n, n = state_dimension
    # inputs u_k \in R^m, m = input_dimension
    # parameters p \in R^l, l = parameter_dimension
    # 
    chosen_kinematic_module = importlib.import_module(f"kinematics.{kinematic_type}") # for this to work, the filename of the python script, defining the kinematic, always has to match the ROS parameter kinematic_type
    discrete_ssm:casadi.Function = chosen_kinematic_module.get_time_discrete_model(use_rk4)
    kinematic_information:kinematics.kinematic.KinematicInformation = chosen_kinematic_module.get_kinematic_information()

    # ONLY TEMPORARARY:
    kinematic_parameters = casadi.SX.zeros(kinematic_information.parameter_dimension)
    # TODO only temporary. These should be actual values (converted to casadi.SX) instead of symbolic variables


    state_dimension = kinematic_information.state_dimension
    input_dimension = kinematic_information.input_dimension
    parameter_dimension = kinematic_information.parameter_dimension
    N = length_prediction_horizon
    # for all variables, the column-index corresponds to k (even if k=0 is not used)
    #
    # States (for k+0 ... k+N):
    states = casadi.SX.sym("states", state_dimension, N+1)
    positions_x        = states[kinematic_information.state_index["x"],:]
    positions_y        = states[kinematic_information.state_index["y"],:]
    heading_angles     = states[kinematic_information.state_index["heading_angle"],:]
    linear_velocities  = states[kinematic_information.state_index["linear_velocity"],:]
    angular_velocities = states[kinematic_information.state_index["angular_velocity"],:]
    positions = casadi.vertcat(positions_x, positions_y)
    initial_state = states[:, 0]
    states_except_initial = states[:, 1:]
    #
    # Inputs (for k+0 ... k+N-1):
    control_inputs = casadi.SX.sym("control_inputs", input_dimension, N)
    linear_accelerations  = control_inputs[kinematic_information.input_index["linear_acceleration"],:]
    angular_accelerations = control_inputs[kinematic_information.input_index["angular_acceleration"],:]
    #
    # System Parameters:

    # -------------Reference related-------------
    # 
    # Reference (for k+0 ... k+N):
    reference_points = casadi.SX.sym('reference_points', 2, N+1) # x- and y-koordinates
    reference_velocities = casadi.SX.sym('reference_velocities', 1, N+1) # linear velocities
    reference_heading_angles = casadi.SX.sym("reference_heading_angles", 1, N+1)

    # -------------Obstacles related-------------
    #
    A_list = []
    b_list = []
    obstacles_inequality_matrix = casadi.SX.zeros(0, 3)
    for index_obst in range(max_number_obstacles):
        A = casadi.SX.sym(f"A_{index_obst}_", max_number_verteces_per_obstacles, 2)
        b = casadi.SX.sym(f"b_{index_obst}_", max_number_verteces_per_obstacles, 1)
        A_list.append(A)
        b_list.append(b)
        A_and_b = casadi.horzcat(A, b)
        obstacles_inequality_matrix = casadi.vertcat(obstacles_inequality_matrix, A_and_b)
    obstacles_are_on = casadi.SX.sym("obstacles_are_on", max_number_obstacles)
    edges_are_on = casadi.SX.sym("edges_are_on", max_number_obstacles, max_number_verteces_per_obstacles)

    # -------------decision variables and parameter -------------
    # 
    # further decision variables:
    weight_k = casadi.SX.sym('weight_k', 1, N+1)
    slag_variable_static_obstacles = casadi.SX.sym("slag_variable_static_obstacles", 1)
    #     
    # decision variables
    decision_variables = casadi.vertcat(
        casadi_utility.reshape_to_n_columns(states_except_initial, 1),
        casadi_utility.reshape_to_n_columns(control_inputs, 1),
        slag_variable_static_obstacles)
    #
    # (Casadi) Parameters (not to be confused with kinematic parameters!)
    param = casadi.vertcat(
        initial_state,
        casadi_utility.reshape_to_n_columns(reference_points, 1),
        casadi_utility.reshape_to_n_columns(reference_velocities, 1),
        casadi_utility.reshape_to_n_columns(weight_k, 1),
        casadi_utility.reshape_to_n_columns(obstacles_inequality_matrix, 1),
        casadi_utility.reshape_to_n_columns(obstacles_are_on, 1),
        casadi_utility.reshape_to_n_columns(edges_are_on, 1),
        casadi_utility.reshape_to_n_columns(reference_heading_angles, 1))


    # ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    # -------------Constraints-------------
    g = casadi.SX.sym('unnused_name', 0, 1)
    glb = []
    gub = []
    #
    # equality (kinematic) constraints softened to inequality constraints with state_const_tolerance tolerance
    sample_time = mpc_cycle_time
    for k in range(N): # k = 0 ... N-1
        g = casadi.vertcat(g, states[:,(k+1)] - discrete_ssm(states[:,k], control_inputs[:,k], sample_time, kinematic_parameters))
        for n in range(state_dimension):
            glb.append(-state_const_tolerance)
            gub.append(state_const_tolerance)
    #
    # Inequality constraints
    #
    # velocities
    for k in range(1, N+1): # k = 1 ... N
        g = casadi.vertcat(g, linear_velocities[k])
        glb.append(-max_linear_velocity)
        gub.append(max_linear_velocity)
        g = casadi.vertcat(g, angular_velocities[k])
        glb.append(-max_angular_velocity)
        gub.append(max_angular_velocity)
    #
    # accelerations
    for k in range(N): # k = 0 ... N-1
        g = casadi.vertcat(g, linear_accelerations[k])
        glb.append(-max_linear_acceleration)
        gub.append(max_linear_acceleration)
        g = casadi.vertcat(g, angular_accelerations[k])
        glb.append(-max_angular_acceleration)
        gub.append(max_angular_acceleration)
    # 
    # polygons
    def sigmoid(x):
        return 1/(1+casadi.exp(-x))
        # return 0.5 * x / (1+casadi.fabs(x)) + 0.5 # alternative sigmoid function
    for k in range(1, N+1): # k = 1 ... N
        position = positions[:,k]
        all_obstacles = casadi.SX.zeros(1)
        for index_obst in range(max_number_obstacles):
            obst = casadi.SX.ones(1)
            A_obst = A_list[index_obst]
            b_obst = b_list[index_obst]
            for index_edge in range(max_number_verteces_per_obstacles):
                a = A_obst[index_edge,:]
                b = b_obst[index_edge,:]
                edge_is_on = edges_are_on[index_obst, index_edge]
                edge = (1-edge_is_on) + edge_is_on * sigmoid(sigmoid_scaling_const * (b - a @ position) )
                obst = obst * edge
            obst = obst * obstacles_are_on[index_obst]
            all_obstacles = all_obstacles + obst
        g = casadi.vertcat(g, all_obstacles - slag_variable_static_obstacles)
        obstacle_function_threshold = 0.25
        glb.append(-1e6)
        gub.append(obstacle_function_threshold)
        # TODO: consider setting an upper limit on slag_variable_static_obstacles. E.g. slag_variable_static_obstacles < 0.65 to ensure, that we always have all_obstacles < 0.25+0.65. If otherwise the upper bound is raised to 1.0, the constraint is completly ignored.



    # ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------


    # Objective function
    cost = casadi.SX.zeros(1)
    # 
    # Least Square Regulator ("standard" quadratic MPC formulation)
    # (x-x_ref)^T Q (x-x_ref) + u^T R u
    ref_states = casadi.vertcat(reference_points, reference_heading_angles, reference_velocities, casadi.SX.zeros(1, N+1))
    normed_states = casadi.vertcat(positions, heading_angles, linear_velocities, angular_velocities) # the actual state space model depends on the kinematic, but the MPC should behave similar for all robots
    normed_inputs = casadi.vertcat(linear_accelerations, angular_accelerations)
    def Q(k):
        q = casadi.diag(casadi.SX([w_pos, w_pos, w_heading, w_lin_vel, 0]))
        q[0,0] *= weight_k[k]
        q[1,1] *= weight_k[k]
        return q
    R = casadi.diag(casadi.SX([w_lin_acc, w_ang_acc]))
    S = Q(N)
    cost += control_inputs[:,0].T @ R @ control_inputs[:,0] 
    # states[:,0] is a const -> no reason to include in optimization
    for k in range(1, N): # k = 1 ... N-1
        state_error_k = normed_states[:,k]-ref_states[:,k]
        heading_error_angle = state_error_k[2,0]
        heading_error_quaternion_z = casadi.sin(heading_error_angle / 2.0)
        state_error_k[2,0] = heading_error_quaternion_z # because the corresponding part of the cost funtion has to be periodic with 2pi
        cost += (state_error_k.T @ Q(k) @ state_error_k +
                normed_inputs[:,k].T @ R @ normed_inputs[:,k])
    cost += (states[:,N]-ref_states[:,N]).T @ S @ (states[:,N]-ref_states[:,N])
    # 
    # Additional Costs
    #
    # 1. Punishment for small turning radius
    # 1/radius = lin_vel / ang_vel
    # hence introduce a panelty on 1/(radius+epsilon) 
    # with epsilon > 0 to not devide by 0
    for k in range(1, N+1):
        cost += w_radius * (angular_velocities[k]**2) / (linear_velocities[k]**2 +1e-3)
    # 
    # 2. Avoid getting stuck, obstacles_inequality_matrix
    # if the reference position for k=1 is to the side of the robot 
    # at a 90° angle to heading angle. In that case, the robot would consider not moving 
    # until k=1 to be the best option, since it can't drive sideways, resulting in being stationary.
    # To avoid this, we introduce a panelty for the robot not facing the reference point at k=1
    direction_vector_to_x_ref_k1 = reference_points[:,1] - positions[:,0]
    direction_vector_abs = casadi.sqrt( direction_vector_to_x_ref_k1[0]**2 + direction_vector_to_x_ref_k1[1]**2)
    direction_vector_normed = direction_vector_to_x_ref_k1 / direction_vector_abs
    heading_vector_normed = casadi.vertcat(casadi.cos(heading_angles[0]), casadi.sin(heading_angles[0]))
    cos_angle_between_vec = casadi.dot(direction_vector_normed, heading_vector_normed)
    cost += w_avoid_getting_stuck * N * 1/(2.0*cos_angle_between_vec**2 + 0.1*casadi.fabs(angular_velocities[1]) + 1e-6)**2
    #
    # 3. soft constraint of static obstacle avoidance
    cost += w_slag_static_obstacles * N * slag_variable_static_obstacles**2
    # TODO: It would be better to calculate based on slag_variable_static_obstacles how much (by how many meter) the constraint is violated and punish that distance. Otherwise (with slag_variable_static_obstacles**2) there is only a small difference between a large and an even larger violation, since sigmoid(0.95) and sigmopid(0.99) correspond to way different violations.
    # Alternative to try later:
    # def inverse_sigmoid(x):
    #     return -casadi.log(1/x - 1)
    # violation_distance = inverse_sigmoid(obstacle_function_threshold + slag_variable_static_obstacles) / sigmoid_scaling_const
    # cost += w_slag_static_obstacles * N * violation_distance**2
    



    # ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------



    # Construct the optimization problem 
    #
    nlp = {'x':decision_variables, 'f':cost, 'g':g, 'p': param}
    opts = {'print_time': 0,
            'ipopt': {'max_iter': 2000,
                      'print_level': 0,
                      'print_timing_statistics': 'no'}}
    if(use_max_cpu_time):
        opts['ipopt']['max_cpu_time'] = 0.9*mpc_cycle_time
    solver = casadi.nlpsol("solver", "ipopt", nlp, opts)




    # ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------



    #
    # Function that calls solver
    # 
    # Nomenclature: 
    # - '*_in' are inputs to the mpc_cycle_func
    # - '*_ig' is the initial guess
    # - 'opt_*' is optimal (result of optimization)
    initial_state_in = casadi.MX.sym('initial_state_in', state_dimension)
    reference_points_in = casadi.MX.sym('reference_points_in', 2, N+1)
    reference_velocities_in = casadi.MX.sym('reference_velocities_in', 1, N+1)
    states_ig = casadi.MX.sym('states_ig', state_dimension, N+1)
    states_except_initial_ig = states_ig[:, 1:]
    control_inputs_ig = casadi.MX.sym('control_inputs_ig', input_dimension, N)
    weight_k_in = casadi.MX.sym('weight_k_input', 1, N+1)
    obstacles_inequality_matrix_in = casadi.MX.sym('obstacles_inequality_matrix_in', max_number_obstacles*max_number_verteces_per_obstacles, 3)
    obstacles_are_on_in = casadi.MX.sym("obstacles_are_on_in", max_number_obstacles)
    edges_are_on_in = casadi.MX.sym("edges_are_on_in", max_number_obstacles, max_number_verteces_per_obstacles)
    reference_heading_angles_in = casadi.MX.sym("reference_heading_angles_in", 1, N+1)
    # 
    init_guess = casadi.vertcat(
        casadi_utility.reshape_to_n_columns(states_except_initial_ig, 1),
        casadi_utility.reshape_to_n_columns(control_inputs_ig, 1),
        casadi.MX(0.0))
    param_in = casadi.vertcat(
        initial_state_in,
        casadi_utility.reshape_to_n_columns(reference_points_in, 1),
        casadi_utility.reshape_to_n_columns(reference_velocities_in, 1),
        casadi_utility.reshape_to_n_columns(weight_k_in, 1),
        casadi_utility.reshape_to_n_columns(obstacles_inequality_matrix_in, 1),
        casadi_utility.reshape_to_n_columns(obstacles_are_on_in, 1),
        casadi_utility.reshape_to_n_columns(edges_are_on_in, 1),
        casadi_utility.reshape_to_n_columns(reference_heading_angles_in, 1)
    )
    
    # Call the solver symbolically
    sym_result = solver(x0=init_guess, lbg=glb, ubg=gub, p=param_in)
    sym_opt = sym_result["x"]
      
    # Postprocess solution (sym_opt)
    template_for_seperation = [states_except_initial, control_inputs, slag_variable_static_obstacles] # this has to be defined according to 'decision_variables' and 'init_guess'. It has to be complete and in the same order
    opt_states_except_initial, opt_control_inputs, opt_slag_variable_static_obstacles = casadi_utility.split_and_reshape_solution_according_to_template(sym_opt, template_for_seperation) # return values match the order of template
    opt_states = casadi.horzcat(initial_state_in, opt_states_except_initial)

    # create initial guess for next cycle
    next_states_ig = casadi.horzcat(opt_states[:, 1:], opt_states[:, -1]) # shift result to get initial guess of next cycle
    next_control_inputs_ig = casadi.horzcat(opt_control_inputs[:, 1:], opt_control_inputs[:, -1])
    # next_control_inputs_ig = horzcat(opt_control_inputs[:, 1:], MX.zeros(2,1)) # shift result to get initial guess of next cycle
    # next_states_ig = horzcat(opt_states[:, 1:], discrete_ssm(opt_states[:, -1], MX.zeros(2,1)))
    
    # create casadi function
    mpc_cycle_func = casadi.Function(
        'mpc_cycle_func',
        [initial_state_in, reference_points_in, reference_velocities_in, states_ig, control_inputs_ig, weight_k_in, obstacles_inequality_matrix_in, obstacles_are_on_in, edges_are_on_in, reference_heading_angles_in],
        [opt_control_inputs, opt_states, next_states_ig, next_control_inputs_ig])
    
    # serialize casadi function
    directory = os.path.dirname(os.path.realpath(__file__))
    with open(os.path.join(directory, kinematic_file_name + ".json"), "w") as kinematic_information_file:
        json.dump(asdict(kinematic_information), kinematic_information_file)
    mpc_cycle_func.save(os.path.join(directory, mpc_file_name + ".casadi"))
    discrete_ssm.save(os.path.join(directory, kinematic_file_name + ".casadi"))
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
    arg_parser.add_argument("--w_heading",                type=float, default=1.0)
    arg_parser.add_argument("--w_lin_vel",                type=float, default=1.0)
    arg_parser.add_argument("--w_lin_acc",                type=float, default=1.0)
    arg_parser.add_argument("--w_ang_acc",                type=float, default=1.0)
    arg_parser.add_argument("--w_radius",                 type=float, default=1.0)
    arg_parser.add_argument("--w_avoid_getting_stuck",    type=float, default=1.0)
    arg_parser.add_argument("--w_slag_static_obstacles",  type=float, default=1.0e6)
    arg_parser.add_argument("--mpc_file_name",            type=str, default="mpc")
    arg_parser.add_argument("--kinematic_file_name",      type=str, default="kinematic")
    arg_parser.add_argument("--max_number_obstacles",     type=int, default=8)
    arg_parser.add_argument("--max_number_verteces_per_obstacles", type=int, default=8)
    arg_parser.add_argument("--sigmoid_scaling_const",    type=float, default=7.0)
    arg_parser.add_argument("--kinematic_type",           type=str, default="differential")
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
        w_heading                 = args.w_heading,
        w_lin_vel                 = args.w_lin_vel,
        w_lin_acc                 = args.w_lin_acc,
        w_ang_acc                 = args.w_ang_acc,
        w_radius                  = args.w_radius,
        w_avoid_getting_stuck     = args.w_avoid_getting_stuck,
        w_slag_static_obstacles   = args.w_slag_static_obstacles,
        mpc_file_name             = args.mpc_file_name,
        kinematic_file_name       = args.kinematic_file_name,
        max_number_obstacles      = args.max_number_obstacles,
        max_number_verteces_per_obstacles   = args.max_number_verteces_per_obstacles,
        sigmoid_scaling_const     = args.sigmoid_scaling_const,
        kinematic_type            = args.kinematic_type,
    )