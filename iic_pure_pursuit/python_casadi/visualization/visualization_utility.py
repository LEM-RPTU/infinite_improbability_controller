"""Shared code of the plot_*.py scripts: builds an MPC problem, a test scenario, and solves one cycle.

Only for visualizing the MPC problem; never called by the controller at runtime.
--mpc_problem chooses the problem:
  kinematics_only     mpc_problems/kinematics_only.py (stage A.1: kinematic model and limits, no obstacles), the default
  create_mpc_problem  create_mpc_problem.py (the problem of the old controller PurePursuitIIC, with static obstacles)
Every plot script takes the same command line arguments as the chosen problem's script (parameters that are not given take
their defaults), plus the scenario arguments of add_scenario_arguments() and --save.
"""

import sys
import os
import time
import argparse
import importlib
from dataclasses import dataclass
import numpy as np
import casadi
import matplotlib.pyplot as plot
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) # python_casadi/, for the MPC problems, kinematics/ and mpc_components/
import casadi_utility
import create_mpc_problem
from mpc_problems import mpc_problem, kinematics_only
from mpc_problems.mpc_problem import MpcProblemDefinition
from mpc_components.mpc_components_utility import get_mpc_components_parameters_information, get_param


# ------------------------------------------------------------------------------------------------
# MPC problem
# ------------------------------------------------------------------------------------------------

MPC_PROBLEMS = ("kinematics_only", "create_mpc_problem")


def load_mpc_problem() -> tuple[MpcProblemDefinition, argparse.Namespace]:
    # returns the problem and the arguments of its script, plus 'mpc_problem' (the name of the problem)
    arg_parser = argparse.ArgumentParser(allow_abbrev=False)
    arg_parser.add_argument("--mpc_problem", choices=MPC_PROBLEMS, default="kinematics_only")
    problem_name = arg_parser.parse_known_args()[0].mpc_problem
    args = create_mpc_problem.parse_arguments() if problem_name == "create_mpc_problem" else kinematics_only.parse_arguments()
    args.mpc_problem = problem_name
    if "--mpc_components" not in sys.argv:
        # like the C++ controller: without a list, the default components of the kinematic are used
        kinematic_module = importlib.import_module(f"kinematics.{args.kinematic_type}")
        sys.argv += ["--mpc_components"] + kinematic_module.get_kinematic_information().default_mpc_components
    if problem_name == "create_mpc_problem":
        definition = define_problem_of_create_mpc_problem(args)
    else:
        definition = kinematics_only.define_mpc_problem(args)
    print_parameters(args, definition)
    return definition, args


def define_problem_of_create_mpc_problem(args: argparse.Namespace) -> MpcProblemDefinition:
    # the old controller's problem, in the MpcProblemDefinition of mpc_problems/mpc_problem.py
    old = create_mpc_problem.define_mpc_problem(
        mpc_cycle_time=args.mpc_cycle_time,
        use_rk4=args.use_rk4,
        length_prediction_horizon=args.length_prediction_horizon,
        state_const_tolerance=args.state_const_tolerance,
        w_slag_static_obstacles=args.w_slag_static_obstacles,
        max_number_obstacles=args.max_number_obstacles,
        max_number_verteces_per_obstacles=args.max_number_verteces_per_obstacles,
        sigmoid_scaling_const=args.sigmoid_scaling_const,
        kinematic_type=args.kinematic_type)
    return MpcProblemDefinition(
        N=old.N, sample_time=old.sample_time, kinematic_module=old.kinematic_module,
        kinematic_information=old.kinematic_information, kinematic_params=old.kinematic_params, discrete_ssm=old.discrete_ssm,
        symbols=old.symbols,
        decision_variable_parts=["states_except_initial", "control_inputs", "slag_variable_static_obstacles"],  # order of create_mpc_problem.py
        param_parts=["initial_state", "reference_points", "reference_velocities", "weight_k",
                     "obstacles_inequality_matrix", "obstacles_are_on", "edges_are_on", "reference_heading_angles"],
        cost_terms=old.cost_terms, g=old.g, glb=old.glb, gub=old.gub, constraint_labels=old.constraint_labels,
        obstacle_function=old.obstacle_function)


def print_parameters(args: argparse.Namespace, definition: MpcProblemDefinition):
    print(f"MPC problem '{args.mpc_problem}' with these parameters (not given ones are defaults):")
    for name, value in vars(args).items():
        print(f"  {name}: {value}")
    print("  kinematic parameters:")
    for name, value in definition.kinematic_params.items():
        print(f"    {name}: {value}")
    print("  mpc_components parameters:")
    for name in get_mpc_components_parameters_information().default:
        print(f"    {name}: {get_param(name)}")
    print(f"  -> {definition.decision_variables.size1()} decision variables, {definition.g.size1()} constraints, "
          f"cost terms: {', '.join(definition.cost_terms)}")


def state_names(definition: MpcProblemDefinition) -> list[str]:
    index = definition.kinematic_information.state_index
    return sorted(index, key=index.get)


def input_names(definition: MpcProblemDefinition) -> list[str]:
    index = definition.kinematic_information.input_index
    return sorted(index, key=index.get)


# ------------------------------------------------------------------------------------------------
# Test scenario: a global plan, the robot's initial state and polygon obstacles
# ------------------------------------------------------------------------------------------------

def add_scenario_arguments(arg_parser: argparse.ArgumentParser):
    arg_parser.add_argument("--desired_velocity", type=float, default=0.5, help="velocity along the global plan [m/s]")
    arg_parser.add_argument("--initial_y", type=float, default=-0.2, help="lateral offset of the robot from the global plan at the start [m]")
    arg_parser.add_argument("--no_obstacle", action="store_true", help="scenario without the obstacle on the global plan")
    arg_parser.add_argument("--save", type=str, default="", help="save the figures as PNG into this directory instead of showing them")


@dataclass
class Scenario:
    global_plan: np.ndarray        # (number of poses, 2), x and y like nav_msgs/Path, 5 cm apart
    initial_state: np.ndarray      # (state_dimension,)
    obstacles: list                # polygons (number of vertices, 2), counterclockwise, already expanded by the robot's size
    desired_velocity: float


def create_scenario(definition: MpcProblemDefinition, scenario_args: argparse.Namespace) -> Scenario:
    # global plan: 2 m straight, a 90 degree left turn with 1.5 m radius, 2 m straight
    straight_1 = np.column_stack([np.arange(0.0, 2.0, 0.05), np.zeros(40)])
    angles = np.arange(0.0, np.pi/2, 0.05/1.5)
    curve = np.column_stack([2.0 + 1.5*np.sin(angles), 1.5 - 1.5*np.cos(angles)])
    straight_2 = np.column_stack([np.full(41, 3.5), np.arange(1.5, 3.55, 0.05)])
    global_plan = np.vstack([straight_1, curve, straight_2])

    # the robot starts with an offset next to the plan, standing still, heading along the plan
    initial_state = np.zeros(definition.kinematic_information.state_dimension)
    index = definition.kinematic_information.state_index
    initial_state[index["y"]] = scenario_args.initial_y

    # a box (already expanded by the robot's size, like in PolygonObstacles) that partly blocks the plan,
    # only for problems with obstacles
    has_obstacles = definition.obstacle_function is not None and not scenario_args.no_obstacle
    obstacles = [np.array([[1.3, -0.05], [1.8, -0.05], [1.8, 0.4], [1.3, 0.4]])] if has_obstacles else []
    return Scenario(global_plan, initial_state, obstacles, scenario_args.desired_velocity)


@dataclass
class References:
    points: np.ndarray             # (2, N+1)
    velocities: np.ndarray         # (1, N+1)
    heading_angles: np.ndarray     # (1, N+1)
    weight_k: np.ndarray           # (1, N+1)


def compute_references(definition: MpcProblemDefinition, scenario: Scenario) -> References:
    # same as ReferencesToMPC in references_to_mpc.cpp (without waypoints, so weight_k is 1 everywhere)
    N = definition.N
    index = definition.kinematic_information.state_index
    position = scenario.initial_state[[index["x"], index["y"]]]
    plan = scenario.global_plan
    index_closest = int(np.argmin(np.linalg.norm(plan - position, axis=1)))
    distance_between_references = scenario.desired_velocity * definition.sample_time
    points = [plan[index_closest]]
    goal_reached_at_k = [False]
    path_length = 0.0
    for i in range(index_closest + 1, len(plan)):
        if len(points) > N:
            break
        path_length += np.linalg.norm(plan[i] - plan[i-1])
        if path_length > len(points) * distance_between_references:
            points.append(plan[i])
            goal_reached_at_k.append(False)
    while len(points) < N + 1:     # plan too short: stay at the goal
        points.append(plan[-1])
        goal_reached_at_k.append(True)
    points = np.array(points)

    goal_heading = np.arctan2(*(plan[-1] - plan[-2])[::-1])
    heading_angles = np.zeros(N + 1)
    for k in range(N + 1):
        if goal_reached_at_k[k]:
            heading_angles[k] = goal_heading
        else:
            direction = points[min(k+1, N)] - points[max(k-1, 0)]
            heading_angles[k] = np.arctan2(direction[1], direction[0]) % (2*np.pi)
    velocities = np.where(goal_reached_at_k, 0.0, scenario.desired_velocity)
    return References(points.T, velocities[None, :], heading_angles[None, :], np.ones((1, N + 1)))


def obstacle_inequalities(definition: MpcProblemDefinition, obstacles: list) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    # same as PolygonObstacles::calculate_obstacles_inequality_matrix and normalize_rows_of_obstacles_inequality_matrix:
    # point p is inside polygon i if b - a * p > 0 for all of its edges (a, b), with |a| = 1
    max_obstacles, max_vertices = definition.symbols["edges_are_on"].shape
    inequality_matrix = np.zeros((max_obstacles * max_vertices, 3))
    obstacles_are_on = np.zeros(max_obstacles)
    edges_are_on = np.zeros((max_obstacles, max_vertices))
    for index_obstacle, polygon in enumerate(obstacles[:max_obstacles]):
        obstacles_are_on[index_obstacle] = 1.0
        for index_vertex in range(min(len(polygon), max_vertices)):
            vertex, next_vertex = polygon[index_vertex], polygon[(index_vertex + 1) % len(polygon)]
            dx, dy = next_vertex - vertex
            row = np.array([dy, -dx, vertex[0]*dy - vertex[1]*dx])
            inequality_matrix[index_obstacle * max_vertices + index_vertex] = row / np.hypot(dx, dy)
            edges_are_on[index_obstacle, index_vertex] = 1.0
    return inequality_matrix, obstacles_are_on, edges_are_on


def parameter_values(definition: MpcProblemDefinition, scenario: Scenario, references: References) -> dict:
    # name -> value of every entry of definition.param_parts
    values = {"initial_state": scenario.initial_state, "reference_points": references.points,
              "reference_velocities": references.velocities, "reference_heading_angles": references.heading_angles,
              "weight_k": references.weight_k}
    if "edges_are_on" in definition.param_parts:
        values["obstacles_inequality_matrix"], values["obstacles_are_on"], values["edges_are_on"] = \
            obstacle_inequalities(definition, scenario.obstacles)
    return {name: values[name] for name in definition.param_parts}


def pack_param(definition: MpcProblemDefinition, scenario: Scenario, references: References) -> casadi.DM:
    # the casadi parameter vector of the solver, built by the same symbols as the problem
    pack = casadi.Function("pack_param", [definition.symbols[name] for name in definition.param_parts], [definition.param])
    return pack(*parameter_values(definition, scenario, references).values())


# ------------------------------------------------------------------------------------------------
# Solving one MPC cycle
# ------------------------------------------------------------------------------------------------

@dataclass
class Solution:
    decision_variables: casadi.DM
    states: np.ndarray             # (state_dimension, N+1), including the initial state at k=0
    control_inputs: np.ndarray     # (input_dimension, N)
    slack: float                   # slag_variable_static_obstacles, None for problems without it
    solver_stats: dict             # of IPOPT, e.g. 'return_status' and 'iter_count'
    solve_time: float              # wall time of the solver call [s]


def solve_one_cycle(definition: MpcProblemDefinition, param: casadi.DM, initial_state: np.ndarray) -> Solution:
    # initial guess like in the first cycle of the controller: standing at the initial state, no inputs
    # (other decision variables, e.g. slack variables, start at 0), like mpc_problem.create_mpc_cycle_function
    solver = mpc_problem.create_solver(definition, use_max_cpu_time=False)
    initial_guess_of = {"states_except_initial": np.tile(initial_state[:, None], (1, definition.N))}
    x0 = casadi.vertcat(*[
        casadi_utility.reshape_to_n_columns(casadi.DM(initial_guess_of.get(name, np.zeros(definition.symbols[name].shape))), 1)
        for name in definition.decision_variable_parts])
    start = time.perf_counter()
    result = solver(x0=x0, p=param, lbg=definition.glb, ubg=definition.gub)
    solve_time = time.perf_counter() - start
    return solution_from_decision_variables(definition, result["x"], initial_state, solver.stats(), solve_time)


def solution_from_decision_variables(definition: MpcProblemDefinition, decision_variables: casadi.DM,
                                     initial_state: np.ndarray, solver_stats: dict = None, solve_time: float = 0.0) -> Solution:
    template = [definition.symbols[name] for name in definition.decision_variable_parts]
    parts = dict(zip(definition.decision_variable_parts,
                     casadi_utility.split_and_reshape_solution_according_to_template(decision_variables, template)))
    states = np.column_stack([initial_state, np.array(parts["states_except_initial"])])
    slack = float(parts["slag_variable_static_obstacles"]) if "slag_variable_static_obstacles" in parts else None
    return Solution(decision_variables, states, np.array(parts["control_inputs"]), slack, solver_stats or {}, solve_time)


def solve_with_exported_function(definition: MpcProblemDefinition, args: argparse.Namespace, scenario: Scenario,
                                 references: References) -> tuple[np.ndarray, np.ndarray]:
    # one cycle with the function that the C++ controller loads (initial guess as in solve_one_cycle): (opt_states, cmd_vel)
    states_ig = np.tile(scenario.initial_state[:, None], (1, definition.N + 1))
    inputs_ig = np.zeros(definition.symbols["control_inputs"].shape)
    values = parameter_values(definition, scenario, references)
    if args.mpc_problem == "create_mpc_problem":
        mpc_cycle_func = create_mpc_problem.create_mpc_cycle_function(definition, create_mpc_problem.create_solver(definition, args.use_max_cpu_time))
        result = mpc_cycle_func(values["initial_state"], values["reference_points"], values["reference_velocities"], states_ig, inputs_ig,
                                values["weight_k"], values["obstacles_inequality_matrix"], values["obstacles_are_on"],
                                values["edges_are_on"], values["reference_heading_angles"])
        opt_states, cmd_vel = result[1], result[4]
    else:
        mpc_cycle_func = mpc_problem.create_mpc_cycle_function(definition, mpc_problem.create_solver(definition, args.use_max_cpu_time))
        result = mpc_cycle_func(**values, states_ig=states_ig, control_inputs_ig=inputs_ig)
        opt_states, cmd_vel = result["opt_states"], result["cmd_vel"]
    return np.array(opt_states), np.array(cmd_vel).ravel()


def evaluate_problem(definition: MpcProblemDefinition, decision_variables, param) -> tuple[np.ndarray, dict]:
    # values of all constraints g and of every cost term for the given decision variables
    evaluate = casadi.Function("evaluate", [definition.decision_variables, definition.param],
                               [definition.g] + list(definition.cost_terms.values()))
    values = evaluate(decision_variables, param)
    constraint_values = np.array(values[0]).ravel()
    cost_values = {name: float(value) for name, value in zip(definition.cost_terms, values[1:])}
    return constraint_values, cost_values


# ------------------------------------------------------------------------------------------------
# Plotting
# ------------------------------------------------------------------------------------------------

def plot_scenario(axis, definition: MpcProblemDefinition, scenario: Scenario, references: References, param=None, heatmap=True):
    # global plan, reference points, obstacles and (optionally) the obstacle function as background
    if heatmap and scenario.obstacles and param is not None:
        xs, ys, values = obstacle_function_grid(definition, param, scenario)
        mesh = axis.pcolormesh(xs, ys, values, cmap="Greys", vmin=0, vmax=1, shading="auto")
        plot.colorbar(mesh, ax=axis, label="obstacle function")
        threshold = obstacle_threshold(definition)
        axis.contour(xs, ys, values, levels=[threshold], colors="red", linewidths=1)
        axis.plot([], [], color="red", linewidth=1, label=f"obstacle function = {threshold} (constraint limit)")
    for polygon in scenario.obstacles:
        closed = np.vstack([polygon, polygon[:1]])
        axis.plot(closed[:, 0], closed[:, 1], color="black", linewidth=2)
    if scenario.obstacles:
        axis.plot([], [], color="black", linewidth=2, label="obstacle polygon (expanded)")
    axis.plot(scenario.global_plan[:, 0], scenario.global_plan[:, 1], color="lightgreen", linewidth=4, zorder=1, label="global plan")
    axis.plot(references.points[0], references.points[1], "x", color="green", zorder=3, label="reference points and headings")
    axis.quiver(references.points[0], references.points[1], np.cos(references.heading_angles[0]), np.sin(references.heading_angles[0]),
                color="green", scale=25, width=0.004, zorder=3)
    axis.set_aspect("equal")
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")


def plot_trajectory(axis, definition: MpcProblemDefinition, states: np.ndarray, label: str, color="blue"):
    index = definition.kinematic_information.state_index
    x, y, heading = states[index["x"]], states[index["y"]], states[index["heading_angle"]]
    axis.plot(x, y, "o-", color=color, markersize=3, zorder=4, label=label)
    axis.quiver(x, y, np.cos(heading), np.sin(heading), color=color, scale=25, width=0.004, zorder=4)


def step_values(values: np.ndarray) -> np.ndarray:
    # inputs u_0 ... u_{N-1} are held for one step each: repeat the last one so that a step plot over k = 0 ... N shows all of them
    return np.append(values, values[-1])


def obstacle_function_grid(definition: MpcProblemDefinition, param, scenario: Scenario, resolution=0.025):
    margin = 1.0
    x_min, y_min = scenario.global_plan.min(axis=0) - margin
    x_max, y_max = scenario.global_plan.max(axis=0) + margin
    xs, ys = np.meshgrid(np.arange(x_min, x_max, resolution), np.arange(y_min, y_max, resolution))
    positions = np.vstack([xs.ravel(), ys.ravel()])
    values = definition.obstacle_function.map(positions.shape[1])(positions, param)
    return xs, ys, np.array(values).reshape(xs.shape)


def obstacle_threshold(definition: MpcProblemDefinition) -> float:
    rows = [i for i, (name, _) in enumerate(definition.constraint_labels) if name.startswith("static obstacles")]
    return definition.gub[rows[0]]


def show_or_save(figures: dict, save_directory: str):
    # figures: file name -> matplotlib figure
    if save_directory:
        os.makedirs(save_directory, exist_ok=True)
        for name, figure in figures.items():
            path = os.path.join(save_directory, name + ".png")
            figure.savefig(path, dpi=110, bbox_inches="tight")
            print(f"saved {path}")
    else:
        plot.show()
