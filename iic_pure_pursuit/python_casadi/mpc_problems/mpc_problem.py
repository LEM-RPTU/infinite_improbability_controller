"""Shared core of the MPC problems in this folder (one file per stage, e.g. kinematics_only.py).

A stage builds its problem step by step on an MpcProblemDefinition:
  definition = new_definition(...)                      # states, inputs and references of the tracking problem
  add_kinematic_model_constraints(definition, ...)      # x_{k+1} = f(x_k, u_k)
  add_kinematic_limits(definition)                      # velocity, acceleration, steering ... limits of the kinematic
  add_mpc_components(definition)                        # cost terms, e.g. lqr_for_differential
  ... stage specific parts (obstacles), added with add_symbol() and add_constraint() ...
Then create_mpc_cycle_function() turns it into the casadi.Function that the C++ controller loads (see export()).
"""

import os
import importlib
from dataclasses import dataclass, field
import casadi
import casadi_utility
from kinematics.kinematic import KinematicInformation, get_kinematic_params
from mpc_components.mpc_components_utility import get_mpc_components_module


@dataclass
class MpcProblemDefinition:
    """Everything that defines the optimization problem, kept together so that it can be inspected and visualized.

    The objective is the sum of 'cost_terms'. The constraints are glb <= g <= gub, and row i of g is described by
    constraint_labels[i] = (name, k), e.g. ("linear_velocity", 3) for the velocity limit at time step k=3.
    The solver's decision variables and (casadi) parameters are the entries of 'symbols' named in decision_variable_parts
    and param_parts, each flattened column by column and stacked in this order.
    """
    N: int                                  # length of the prediction horizon
    sample_time: float                      # time between two steps k and k+1 (= mpc_cycle_time)
    kinematic_module: object                # the python module kinematics/<kinematic_type>.py
    kinematic_information: KinematicInformation
    kinematic_params: dict                  # name -> value of the kinematic parameters (e.g. max_linear_velocity)
    discrete_ssm: casadi.Function           # x_{k+1} = discrete_ssm(x_k, u_k, sample_time, kinematic_params)
    symbols: dict                           # name -> casadi.SX of all variables and parameters
    decision_variable_parts: list           # names in symbols: what the solver optimizes
    param_parts: list                       # names in symbols: what is given to the solver in every cycle (casadi parameters, not kinematic parameters)
    cost_terms: dict = field(default_factory=dict)  # name -> casadi.SX
    g: casadi.SX = field(default_factory=lambda: casadi.SX(0, 1))
    glb: list = field(default_factory=list)
    gub: list = field(default_factory=list)
    constraint_labels: list = field(default_factory=list)  # one (name, k) per row of g
    obstacle_function: casadi.Function = None  # (position, param) -> value that the obstacle constraints limit; None without obstacles

    @property
    def decision_variables(self) -> casadi.SX:
        return stack(self.symbols, self.decision_variable_parts)

    @property
    def param(self) -> casadi.SX:
        return stack(self.symbols, self.param_parts)

    def cost(self) -> casadi.SX:
        return sum(self.cost_terms.values(), casadi.SX.zeros(1))


def stack(symbols: dict, names: list):
    return casadi.vertcat(*[casadi_utility.reshape_to_n_columns(symbols[name], 1) for name in names])


# ------------------------------------------------------------------------------------------------
# Building the problem
# ------------------------------------------------------------------------------------------------

def new_definition(kinematic_type: str, length_prediction_horizon: int, mpc_cycle_time: float, use_rk4: bool) -> MpcProblemDefinition:
    """The tracking problem without constraints and costs: states, inputs and the references from the global plan.

    For all variables, the column index is the time step k (even where k=0 is not used).
    """
    # x_{k+1} = f(x_k, u_k, p) with states x_k, inputs u_k and kinematic parameters p
    kinematic_module = importlib.import_module(f"kinematics.{kinematic_type}") # the file name of the kinematic has to match the ROS parameter kinematic_type
    kinematic_information: KinematicInformation = kinematic_module.get_kinematic_information()
    _, kinematic_params_as_dict = get_kinematic_params(kinematic_information)
    N = length_prediction_horizon

    states = casadi.SX.sym("states", kinematic_information.state_dimension, N+1)   # k = 0 ... N
    symbols = {
        "states": states,
        "initial_state": states[:, 0],                  # given (measured and predicted over the computation time)
        "states_except_initial": states[:, 1:],         # optimized
        "control_inputs": casadi.SX.sym("control_inputs", kinematic_information.input_dimension, N),  # k = 0 ... N-1
        "reference_points": casadi.SX.sym("reference_points", 2, N+1),               # x and y
        "reference_velocities": casadi.SX.sym("reference_velocities", 1, N+1),       # linear velocities
        "reference_heading_angles": casadi.SX.sym("reference_heading_angles", 1, N+1),
        "weight_k": casadi.SX.sym("weight_k", 1, N+1),  # weight of the position error at k (higher at waypoints)
    }
    return MpcProblemDefinition(
        N=N, sample_time=mpc_cycle_time,
        kinematic_module=kinematic_module, kinematic_information=kinematic_information,
        kinematic_params=kinematic_params_as_dict, discrete_ssm=kinematic_module.get_time_discrete_model(use_rk4),
        symbols=symbols,
        decision_variable_parts=["states_except_initial", "control_inputs"],
        param_parts=["initial_state", "reference_points", "reference_velocities", "reference_heading_angles", "weight_k"])


def add_symbol(definition: MpcProblemDefinition, name: str, symbol: casadi.SX, is_decision_variable: bool):
    # e.g. a slack variable (decision variable) or the obstacles (parameter) of a later stage
    definition.symbols[name] = symbol
    (definition.decision_variable_parts if is_decision_variable else definition.param_parts).append(name)


def add_constraint(definition: MpcProblemDefinition, expression: casadi.SX, lower_bound: float, upper_bound: float, name: str, k: int):
    # one scalar constraint: lower_bound <= expression <= upper_bound, labeled (name, k) for the visualization
    definition.g = casadi.vertcat(definition.g, expression)
    definition.glb.append(lower_bound)
    definition.gub.append(upper_bound)
    definition.constraint_labels.append((name, k))


def add_kinematic_model_constraints(definition: MpcProblemDefinition, state_const_tolerance: float):
    # x_{k+1} = f(x_k, u_k) as equality constraints, softened to +/- state_const_tolerance
    states = definition.symbols["states"]
    control_inputs = definition.symbols["control_inputs"]
    kinematic_params = casadi.DM([definition.kinematic_params[name] for name in index_order(definition.kinematic_information.parameter_index)])
    state_names = index_order(definition.kinematic_information.state_index)
    for k in range(definition.N): # k = 0 ... N-1
        next_state = definition.discrete_ssm(states[:, k], control_inputs[:, k], definition.sample_time, kinematic_params)
        for n, state_name in enumerate(state_names):
            add_constraint(definition, states[n, k+1] - next_state[n], -state_const_tolerance, state_const_tolerance,
                           f"kinematic model: {state_name}", k+1)


def add_kinematic_limits(definition: MpcProblemDefinition):
    # the constraints that the kinematic module defines (velocity, acceleration, steering ... limits)
    constraints = {'g': definition.g, 'glb': definition.glb, 'gub': definition.gub, 'labels': definition.constraint_labels}
    definition.kinematic_module.add_kinematic_specific_constraints(
        definition.kinematic_params, definition.N, definition.symbols["states"], definition.symbols["control_inputs"], constraints)
    definition.g = constraints['g']
    definition.glb = constraints['glb']
    definition.gub = constraints['gub']
    label_unlabeled_constraints(definition, f"kinematic limits ({definition.kinematic_information.name})")


def add_mpc_components(definition: MpcProblemDefinition):
    # the mpc_components given by --mpc_components (e.g. lqr_for_differential), each one is a separate cost term
    inputs_for_creating_mpc_components = {name: definition.symbols[name] for name in
        ("states", "control_inputs", "reference_points", "reference_velocities", "reference_heading_angles", "weight_k")}
    for component_module in get_mpc_components_module():
        component_name = component_module.__name__.split('.')[-1]
        cost_and_constraints = {'cost': casadi.SX.zeros(1), 'g': definition.g, 'glb': definition.glb, 'gub': definition.gub,
                                'labels': definition.constraint_labels}
        component_module.appand_to_mpc_definition(definition.kinematic_params, definition.N, inputs_for_creating_mpc_components,
                                                  cost_and_constraints, definition.kinematic_information)
        definition.cost_terms[component_name] = cost_and_constraints['cost']
        definition.g = cost_and_constraints['g']
        definition.glb = cost_and_constraints['glb']
        definition.gub = cost_and_constraints['gub']
        label_unlabeled_constraints(definition, component_name)


def label_unlabeled_constraints(definition: MpcProblemDefinition, name: str):
    # a kinematic module or mpc_component that does not label its constraints still gets them shown, as "<name> (row i)" at k=-1
    while len(definition.constraint_labels) < definition.g.size1():
        definition.constraint_labels.append((f"{name} (row {len(definition.constraint_labels)})", -1))


def index_order(index: dict) -> list:
    # names of e.g. kinematic_information.state_index, sorted by their index
    return sorted(index, key=index.get)


# ------------------------------------------------------------------------------------------------
# Solver and the function that the C++ controller calls in every cycle
# ------------------------------------------------------------------------------------------------

def create_solver(definition: MpcProblemDefinition, use_max_cpu_time: bool) -> casadi.Function:
    nlp = {'x': definition.decision_variables, 'f': definition.cost(), 'g': definition.g, 'p': definition.param}
    opts = {'print_time': 0,
            'ipopt': {'max_iter': 2000,
                      'print_level': 0,
                      'print_timing_statistics': 'no'}}
    if use_max_cpu_time:
        opts['ipopt']['max_cpu_time'] = 0.9*definition.sample_time
    return casadi.nlpsol("solver", "ipopt", nlp, opts)


def create_mpc_cycle_function(definition: MpcProblemDefinition, solver: casadi.Function) -> casadi.Function:
    """mpc_cycle_func: solves one MPC cycle.

    Inputs (by name): one per entry of param_parts (e.g. 'initial_state', 'reference_points'), then the initial guesses
    'states_ig' (state_dimension, N+1) and 'control_inputs_ig' (input_dimension, N). All other decision variables
    (e.g. slack variables) start at 0.
    Outputs (by name): 'opt_control_inputs', 'opt_states' (including k=0), the shifted initial guesses for the next cycle
    'next_states_ig' and 'next_control_inputs_ig', and 'cmd_vel' (6: linear x y z, angular x y z).
    """
    symbols = definition.symbols
    params_in = {name: casadi.MX.sym(name, *symbols[name].shape) for name in definition.param_parts}
    states_ig = casadi.MX.sym("states_ig", *symbols["states"].shape)
    control_inputs_ig = casadi.MX.sym("control_inputs_ig", *symbols["control_inputs"].shape)
    initial_guess_of = {"states_except_initial": states_ig[:, 1:], "control_inputs": control_inputs_ig}
    initial_guess = casadi.vertcat(*[
        casadi_utility.reshape_to_n_columns(initial_guess_of.get(name, casadi.MX.zeros(*symbols[name].shape)), 1)
        for name in definition.decision_variable_parts])
    param_in = casadi.vertcat(*[casadi_utility.reshape_to_n_columns(params_in[name], 1) for name in definition.param_parts])

    # call the solver symbolically and split its result like the decision variables
    result = solver(x0=initial_guess, lbg=definition.glb, ubg=definition.gub, p=param_in)
    opt_parts = casadi_utility.split_and_reshape_solution_according_to_template(
        result["x"], [symbols[name] for name in definition.decision_variable_parts])
    opt = dict(zip(definition.decision_variable_parts, opt_parts))
    opt_states = casadi.horzcat(params_in["initial_state"], opt["states_except_initial"])
    opt_control_inputs = opt["control_inputs"]

    # initial guess of the next cycle: the solution shifted by one step
    next_states_ig = casadi.horzcat(opt_states[:, 1:], opt_states[:, -1])
    next_control_inputs_ig = casadi.horzcat(opt_control_inputs[:, 1:], opt_control_inputs[:, -1])

    cmd_vel = definition.kinematic_module.get_cmd_vel_as_dict(definition.kinematic_params, definition.N, opt_states, opt_control_inputs)

    input_names = list(definition.param_parts) + ["states_ig", "control_inputs_ig"]
    inputs = [params_in[name] for name in definition.param_parts] + [states_ig, control_inputs_ig]
    output_names = ["opt_control_inputs", "opt_states", "next_states_ig", "next_control_inputs_ig", "cmd_vel"]
    outputs = [opt_control_inputs, opt_states, next_states_ig, next_control_inputs_ig, cmd_vel.to_casadi()]
    return casadi.Function("mpc_cycle_func", inputs, outputs, input_names, output_names)


def export(definition: MpcProblemDefinition, use_max_cpu_time: bool, file_path: str) -> casadi.Function:
    mpc_cycle_func = create_mpc_cycle_function(definition, create_solver(definition, use_max_cpu_time))
    mpc_cycle_func.save(file_path)
    print(f"exported {file_path}")
    return mpc_cycle_func


def export_path(script_file: str) -> str:
    # <script name>.casadi next to the script.
    # abspath, not realpath: with 'colcon build --symlink-install' realpath would follow the installed
    # symlink back into src/, but the C++ controller reads the exported files from the install directory.
    return os.path.splitext(os.path.abspath(script_file))[0] + ".casadi"
