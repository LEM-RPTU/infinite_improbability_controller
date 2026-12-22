#!/usr/bin/env python3
"""Defines the MPC problem in CasADi and exports it to 'mpc_problem_definition.casadi'.

At runtime the C++ controller calls this script with all of its ROS parameters (see MPCproblem::call_python_to_export_mpc_problem)
and loads the exported file. The plot_*.py scripts in visualization/ use define_mpc_problem() to visualize the problem;
they are never called at runtime.
"""

import casadi
import os
import argparse
import importlib
from dataclasses import dataclass
import casadi_utility
from kinematics.kinematic import KinematicInformation
from mpc_components.mpc_components_utility import get_mpc_components_module


# attention: indexing of SX like in numpy (not like in casadi with matlab) [firstEntry : (lastEntry+1)]
# common function for casadi: vertcat, horzcat, reshape, transpose, .size, SX.ones, SX.zeros, SX.eye, diag(SX([3, 5])), operator @ for matrix multiplication
# see https://web.casadi.org/docs/#list-of-operations and https://web.casadi.org/docs/#arithmetic-operations


@dataclass
class MpcProblemDefinition:
    """Everything that defines the optimization problem, kept together so that it can be inspected and visualized.

    The objective is the sum of 'cost_terms'. The constraints are glb <= g <= gub, and row i of g is described by
    constraint_labels[i] = (name, k), e.g. ("linear_velocity", 3) for the velocity limit at time step k=3.
    """
    N: int                                  # length of the prediction horizon
    sample_time: float                      # time between two steps k and k+1 (= mpc_cycle_time)
    kinematic_module: object                # the python module kinematics/<kinematic_type>.py
    kinematic_information: KinematicInformation
    kinematic_params: dict                  # name -> value of the kinematic parameters (e.g. max_linear_velocity)
    discrete_ssm: casadi.Function           # x_{k+1} = discrete_ssm(x_k, u_k, sample_time, kinematic_params)
    symbols: dict                           # name -> casadi.SX of all variables and parameters (see define_mpc_problem)
    decision_variables: casadi.SX           # what the solver optimizes
    param: casadi.SX                        # what is given to the solver in every cycle (casadi parameters, not kinematic parameters)
    cost_terms: dict                        # name -> casadi.SX
    g: casadi.SX
    glb: list
    gub: list
    constraint_labels: list                 # one (name, k) per row of g
    obstacle_function: casadi.Function      # (position, param) -> value of the obstacle function that the obstacle constraints limit

    def cost(self) -> casadi.SX:
        return sum(self.cost_terms.values(), casadi.SX.zeros(1))


def define_mpc_problem(mpc_cycle_time, use_rk4, length_prediction_horizon, state_const_tolerance, w_slag_static_obstacles,
                       max_number_obstacles:int, max_number_verteces_per_obstacles:int, sigmoid_scaling_const, kinematic_type:str) -> MpcProblemDefinition:

    # -------------System related-------------
    # x_{k+i+1} = f(x_{k+i}, u_{k+i}, p)
    # states x_k \in R^n, n = state_dimension
    # inputs u_k \in R^m, m = input_dimension
    # parameters p \in R^l, l = parameter_dimension
    #
    chosen_kinematic_module = importlib.import_module(f"kinematics.{kinematic_type}") # for this to work, the filename of the python script, defining the kinematic, always has to match the ROS parameter kinematic_type
    discrete_ssm:casadi.Function = chosen_kinematic_module.get_time_discrete_model(use_rk4)
    kinematic_information:KinematicInformation = chosen_kinematic_module.get_kinematic_information()
    kinematic_params_as_dm, kinematic_params_as_dict = get_kinetic_params(kinematic_information)


    state_dimension = kinematic_information.state_dimension
    input_dimension = kinematic_information.input_dimension
    N = length_prediction_horizon
    # for all variables, the column-index corresponds to k (even if k=0 is not used)
    #
    # States (for k+0 ... k+N):
    states = casadi.SX.sym("states", state_dimension, N+1)
    positions_x        = states[kinematic_information.state_index["x"],:]
    positions_y        = states[kinematic_information.state_index["y"],:]
    positions = casadi.vertcat(positions_x, positions_y)
    initial_state = states[:, 0]
    states_except_initial = states[:, 1:]
    #
    # Inputs (for k+0 ... k+N-1):
    control_inputs = casadi.SX.sym("control_inputs", input_dimension, N)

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

    inputs_for_creating_mpc_components = {
      "states": states,
      "control_inputs": control_inputs,
      "reference_points": reference_points,
      "reference_velocities": reference_velocities,
      "reference_heading_angles": reference_heading_angles,
      "weight_k": weight_k,
    }

    # ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------

    cost_terms = dict() # name -> part of the objective function. The objective function is their sum.
    g = casadi.SX.sym('unnused_name', 0, 1)
    glb = []
    gub = []
    constraint_labels = [] # one (name, k) per row of g, only used for visualization

    # ------------------ Constraints regarding kinematic ------------------
    # equality (kinematic) constraints softened to inequality constraints with state_const_tolerance tolerance
    sample_time = mpc_cycle_time
    state_names = sorted(kinematic_information.state_index, key=kinematic_information.state_index.get)
    for k in range(N): # k = 0 ... N-1
        g = casadi.vertcat(g, states[:,(k+1)] - discrete_ssm(states[:,k], control_inputs[:,k], sample_time, kinematic_params_as_dm))
        for n in range(state_dimension):
            glb.append(-state_const_tolerance)
            gub.append(state_const_tolerance)
            constraint_labels.append((f"kinematic model: {state_names[n]}", k+1))

    # kinematic specific constraints
    constraints = dict()
    constraints['g'] = g
    constraints['glb'] = glb
    constraints['gub'] = gub
    constraints['labels'] = constraint_labels
    chosen_kinematic_module.add_kinematic_specific_constraints(kinematic_params_as_dict, N, states, control_inputs, constraints)
    g = constraints['g']
    glb = constraints['glb']
    gub = constraints['gub']
    label_unlabeled_constraints(constraint_labels, g, f"kinematic limits ({kinematic_type})")


    # ------------ Obstacle (soft) constraints -------------------------
    #
    # polygon obstacles
    def sigmoid(x):
        return 1/(1+casadi.exp(-x))
        # return 0.5 * x / (1+casadi.fabs(x)) + 0.5 # alternative sigmoid function
    def obstacle_function_value(position):
        # close to 1 inside of a polygon, close to 0 outside (summed over all polygons)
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
        return all_obstacles
    for k in range(1, N+1): # k = 1 ... N
        g = casadi.vertcat(g, obstacle_function_value(positions[:,k]) - slag_variable_static_obstacles)
        obstacle_function_threshold = 0.25
        glb.append(float("-inf"))
        gub.append(obstacle_function_threshold)
        constraint_labels.append(("static obstacles: obstacle function - slack", k))
        # TODO: consider setting an upper limit on slag_variable_static_obstacles. E.g. slag_variable_static_obstacles < 0.65 to ensure, that we always have all_obstacles < 0.25+0.65. If otherwise the upper bound is raised to 1.0, the constraint is completly ignored.
    cost_terms["static obstacles slack"] = w_slag_static_obstacles * N * slag_variable_static_obstacles**2
    # TODO: It would be better to calculate based on slag_variable_static_obstacles how much (by how many meter) the constraint is violated and punish that distance. Otherwise (with slag_variable_static_obstacles**2) there is only a small difference between a large and an even larger violation, since sigmoid(0.95) and sigmopid(0.99) correspond to way different violations.
    # Alternative to try later:
    # def inverse_sigmoid(x):
    #     return -casadi.log(1/x - 1)
    # violation_distance = inverse_sigmoid(obstacle_function_threshold + slag_variable_static_obstacles) / sigmoid_scaling_const
    # cost += w_slag_static_obstacles * N * violation_distance**2
    position = casadi.SX.sym("position", 2)
    obstacle_function = casadi.Function("obstacle_function", [position, param], [obstacle_function_value(position)])


    # ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------


    # ---------- Custom components for extending MPC problem definition -----------------------------
    # every component gets an empty cost, so that its part of the objective function can be shown separately
    mpc_components_module = get_mpc_components_module()
    for component_module in mpc_components_module:
      component_name = component_module.__name__.split('.')[-1]
      cost_and_constraints = dict()
      cost_and_constraints['cost'] = casadi.SX.zeros(1)
      cost_and_constraints['g'] = g
      cost_and_constraints['glb'] = glb
      cost_and_constraints['gub'] = gub
      cost_and_constraints['labels'] = constraint_labels
      component_module.appand_to_mpc_definition(kinematic_params_as_dict, N, inputs_for_creating_mpc_components, cost_and_constraints, kinematic_information)
      cost_terms[component_name] = cost_and_constraints['cost']
      g = cost_and_constraints['g']
      glb = cost_and_constraints['glb']
      gub = cost_and_constraints['gub']
      label_unlabeled_constraints(constraint_labels, g, component_name)


    symbols = {
        "states": states,
        "initial_state": initial_state,
        "states_except_initial": states_except_initial,
        "control_inputs": control_inputs,
        "slag_variable_static_obstacles": slag_variable_static_obstacles,
        "reference_points": reference_points,
        "reference_velocities": reference_velocities,
        "reference_heading_angles": reference_heading_angles,
        "weight_k": weight_k,
        "obstacles_inequality_matrix": obstacles_inequality_matrix,
        "obstacles_are_on": obstacles_are_on,
        "edges_are_on": edges_are_on,
    }
    return MpcProblemDefinition(
        N=N, sample_time=sample_time,
        kinematic_module=chosen_kinematic_module, kinematic_information=kinematic_information,
        kinematic_params=kinematic_params_as_dict, discrete_ssm=discrete_ssm,
        symbols=symbols, decision_variables=decision_variables, param=param,
        cost_terms=cost_terms, g=g, glb=glb, gub=gub, constraint_labels=constraint_labels,
        obstacle_function=obstacle_function)


def label_unlabeled_constraints(constraint_labels:list, g:casadi.SX, name:str):
    # a kinematic module or mpc_component that does not label its constraints still gets them shown, as "<name> (row i)" at k=-1
    while len(constraint_labels) < g.size1():
        constraint_labels.append((f"{name} (row {len(constraint_labels)})", -1))


def create_solver(definition:MpcProblemDefinition, use_max_cpu_time:bool) -> casadi.Function:
    nlp = {'x':definition.decision_variables, 'f':definition.cost(), 'g':definition.g, 'p': definition.param}
    opts = {'print_time': 0,
            'ipopt': {'max_iter': 2000,
                      'print_level': 0,
                      'print_timing_statistics': 'no'}}
    if(use_max_cpu_time):
        opts['ipopt']['max_cpu_time'] = 0.9*definition.sample_time
    return casadi.nlpsol("solver", "ipopt", nlp, opts)


def create_mpc_cycle_function(definition:MpcProblemDefinition, solver:casadi.Function) -> casadi.Function:
    #
    # Function that calls solver
    #
    # Nomenclature:
    # - '*_in' are inputs to the mpc_cycle_func
    # - '*_ig' is the initial guess
    # - 'opt_*' is optimal (result of optimization)
    N = definition.N
    state_dimension = definition.kinematic_information.state_dimension
    input_dimension = definition.kinematic_information.input_dimension
    symbols = definition.symbols
    initial_state_in = casadi.MX.sym('initial_state_in', state_dimension)
    reference_points_in = casadi.MX.sym('reference_points_in', 2, N+1)
    reference_velocities_in = casadi.MX.sym('reference_velocities_in', 1, N+1)
    states_ig = casadi.MX.sym('states_ig', state_dimension, N+1)
    states_except_initial_ig = states_ig[:, 1:]
    control_inputs_ig = casadi.MX.sym('control_inputs_ig', input_dimension, N)
    weight_k_in = casadi.MX.sym('weight_k_input', 1, N+1)
    obstacles_inequality_matrix_in = casadi.MX.sym('obstacles_inequality_matrix_in', *symbols["obstacles_inequality_matrix"].shape)
    obstacles_are_on_in = casadi.MX.sym("obstacles_are_on_in", *symbols["obstacles_are_on"].shape)
    edges_are_on_in = casadi.MX.sym("edges_are_on_in", *symbols["edges_are_on"].shape)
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
    sym_result = solver(x0=init_guess, lbg=definition.glb, ubg=definition.gub, p=param_in)
    sym_opt = sym_result["x"]

    # Postprocess solution (sym_opt)
    template_for_seperation = [symbols["states_except_initial"], symbols["control_inputs"], symbols["slag_variable_static_obstacles"]] # this has to be defined according to 'decision_variables' and 'init_guess'. It has to be complete and in the same order
    opt_states_except_initial, opt_control_inputs, opt_slag_variable_static_obstacles = casadi_utility.split_and_reshape_solution_according_to_template(sym_opt, template_for_seperation) # return values match the order of template
    opt_states = casadi.horzcat(initial_state_in, opt_states_except_initial)

    # create initial guess for next cycle
    next_states_ig = casadi.horzcat(opt_states[:, 1:], opt_states[:, -1]) # shift result to get initial guess of next cycle
    next_control_inputs_ig = casadi.horzcat(opt_control_inputs[:, 1:], opt_control_inputs[:, -1])
    # next_control_inputs_ig = horzcat(opt_control_inputs[:, 1:], MX.zeros(2,1)) # shift result to get initial guess of next cycle
    # next_states_ig = horzcat(opt_states[:, 1:], discrete_ssm(opt_states[:, -1], MX.zeros(2,1)))

    # calculate cmd_vel (return value of the controller plugin)
    cmd_vel_as_dict = definition.kinematic_module.get_cmd_vel_as_dict(definition.kinematic_params, N, opt_states, opt_control_inputs)

    # create casadi function
    return casadi.Function(
        'mpc_cycle_func',
        [initial_state_in, reference_points_in, reference_velocities_in, states_ig, control_inputs_ig, weight_k_in, obstacles_inequality_matrix_in, obstacles_are_on_in, edges_are_on_in, reference_heading_angles_in],
        [opt_control_inputs, opt_states, next_states_ig, next_control_inputs_ig, cmd_vel_as_dict.to_casadi()])


def create_mpc_problem(mpc_cycle_time, use_rk4, use_max_cpu_time, length_prediction_horizon, state_const_tolerance, w_slag_static_obstacles,
                       max_number_obstacles:int, max_number_verteces_per_obstacles:int, sigmoid_scaling_const, kinematic_type:str):
    definition = define_mpc_problem(
        mpc_cycle_time, use_rk4, length_prediction_horizon, state_const_tolerance, w_slag_static_obstacles,
        max_number_obstacles, max_number_verteces_per_obstacles, sigmoid_scaling_const, kinematic_type)
    solver = create_solver(definition, use_max_cpu_time)
    mpc_cycle_func = create_mpc_cycle_function(definition, solver)

    # serialize casadi function
    # abspath, not realpath: with 'colcon build --symlink-install' realpath would follow the installed
    # symlink back into src/, but the C++ controller reads the exported files from the install directory.
    directory = os.path.dirname(os.path.abspath(__file__))
    mpc_cycle_func.save(os.path.join(directory, "mpc_problem_definition.casadi"))
    return mpc_cycle_func





def get_kinetic_params(kinematic_info:KinematicInformation) -> tuple[casadi.DM, dict]:
  # values from the command line (the C++ controller passes all of them), otherwise the defaults of the kinematic
  params_as_dm = casadi.DM.zeros(kinematic_info.parameter_dimension)
  params_as_dict = dict()
  arg_parser = argparse.ArgumentParser()
  for param_name, param_index in kinematic_info.parameter_index.items():
    arg_parser.add_argument("--"+param_name,  type=float, default=kinematic_info.parameter_defaults[param_name])
  args, _ = arg_parser.parse_known_args()
  for param_name, param_index in kinematic_info.parameter_index.items():
    param_value = getattr(args, param_name) # eval(f"args.{param_name}")
    params_as_dm[param_index] = param_value
    params_as_dict[param_name] = param_value
  return params_as_dm, params_as_dict


def parse_arguments() -> argparse.Namespace:
    # the kinematic parameters and the parameters of the mpc_components are read later (see get_kinetic_params and mpc_components_utility.get_param)
    arg_parser = argparse.ArgumentParser()
    arg_parser.add_argument("--mpc_cycle_time",           type=float, default=0.5)
    arg_parser.add_argument("--use_rk4",                  action="store_true") # just type=bool doesn't work. It always returns True!
    arg_parser.add_argument("--use_max_cpu_time",         action="store_true")
    arg_parser.add_argument("--length_prediction_horizon",type=int, default=15)
    arg_parser.add_argument("--state_const_tolerance",    type=float, default=1e-3)
    arg_parser.add_argument("--w_slag_static_obstacles",  type=float, default=1.0e6)
    arg_parser.add_argument("--max_number_obstacles",     type=int, default=8)
    arg_parser.add_argument("--max_number_verteces_per_obstacles", type=int, default=8)
    arg_parser.add_argument("--sigmoid_scaling_const",    type=float, default=7.0)
    arg_parser.add_argument("--kinematic_type",           type=str, default="differential")
    args, _ = arg_parser.parse_known_args()
    return args


if __name__ == "__main__":
    args = parse_arguments()
    create_mpc_problem(
        mpc_cycle_time            = args.mpc_cycle_time,
        use_rk4                   = args.use_rk4,
        use_max_cpu_time          = args.use_max_cpu_time,
        length_prediction_horizon = args.length_prediction_horizon,
        state_const_tolerance     = args.state_const_tolerance,
        w_slag_static_obstacles   = args.w_slag_static_obstacles,
        max_number_obstacles      = args.max_number_obstacles,
        max_number_verteces_per_obstacles   = args.max_number_verteces_per_obstacles,
        sigmoid_scaling_const     = args.sigmoid_scaling_const,
        kinematic_type            = args.kinematic_type,
    )

    # for testing this file without ROS, use:
    # python3 create_mpc_problem.py --kinematic_type differential --mpc_components lqr_for_differential
    # python3 create_mpc_problem.py --kinematic_type differential --mpc_components lqr_for_differential cost_on_small_turning_radius
    # python3 create_mpc_problem.py --kinematic_type ackermann --mpc_components lqr_for_ackermann
    # python3 create_mpc_problem.py --kinematic_type ackermann --mpc_components lqr_for_ackermann cost_on_small_turning_radius
    # parameters that are not given take their defaults (see parse_arguments, the kinematics and the mpc_components)
