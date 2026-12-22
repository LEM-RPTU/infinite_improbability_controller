#!/usr/bin/env python3
"""Visualizes the objective function: the cost terms (see MpcProblemDefinition.cost_terms) of --mpc_problem (see visualization_utility.py).

The cost terms are evaluated exactly as the solver sees them, so new mpc_components show up here without changing this script.
Starting from the solution of one MPC cycle, one decision variable at a time is changed and every cost term is evaluated again:
  1) slices: cost change over the change of each state and input at time step --time_step (and of the obstacle slack, if any)
  2) landscape: total cost change over the position (x_k, y_k), with the obstacle constraint's limit as a contour (if any)
Obstacles appear only as constraints (plus the cost of their slack), not in the landscape of the position.

Examples:
  python3 plot_objective.py --kinematic_type differential --use_rk4
  python3 plot_objective.py --kinematic_type ackermann --use_rk4 --time_step 3 --mpc_components lqr_for_ackermann cost_on_small_turning_radius
"""

import argparse
import numpy as np
import casadi
import matplotlib.pyplot as plot
import visualization_utility as vis


def decision_variable_row(definition, matrix_name: str, row: int, column: int) -> int:
    # index in the decision variable vector of entry (row, column) of states_except_initial or control_inputs (column-major)
    offset = 0
    for name in definition.decision_variable_parts:
        rows, columns = definition.symbols[name].shape
        if name == matrix_name:
            return offset + column * rows + row
        offset += rows * columns
    raise ValueError(matrix_name)


def cost_terms_function(definition) -> casadi.Function:
    # one output: the vector of all cost terms (in the order of definition.cost_terms)
    return casadi.Function("cost_terms", [definition.decision_variables, definition.param], [casadi.vertcat(*definition.cost_terms.values())])


def main():
    arg_parser = argparse.ArgumentParser(allow_abbrev=False)
    vis.add_scenario_arguments(arg_parser)
    arg_parser.add_argument("--time_step", type=int, default=None, help="time step k whose states and inputs are varied (default: N/2)")
    scenario_args, _ = arg_parser.parse_known_args()
    definition, mpc_args = vis.load_mpc_problem()
    scenario = vis.create_scenario(definition, scenario_args)
    references = vis.compute_references(definition, scenario)
    param = vis.pack_param(definition, scenario, references)
    solution = vis.solve_one_cycle(definition, param, scenario.initial_state)
    k = scenario_args.time_step if scenario_args.time_step is not None else definition.N // 2
    if not 1 <= k <= definition.N - 1:
        raise ValueError(f"--time_step has to be between 1 and N-1 = {definition.N - 1} (states at k=0 are fixed, inputs exist up to N-1)")
    name = definition.kinematic_information.name
    state_names = vis.state_names(definition)
    input_names = vis.input_names(definition)
    state_index = definition.kinematic_information.state_index
    input_index = definition.kinematic_information.input_index
    cost_terms = cost_terms_function(definition)
    term_names = list(definition.cost_terms)
    optimum = np.array(solution.decision_variables).ravel()
    cost_at_optimum = np.array(cost_terms(optimum, param)).ravel()

    def cost_change(rows: list, values: np.ndarray) -> np.ndarray:
        # (number of candidates, number of cost terms): change of every cost term when the decision variables 'rows' are set to 'values'
        # values: one line per entry of rows, one column per candidate
        values = np.atleast_2d(values)
        number_candidates = values.shape[1]
        candidates = np.tile(optimum[:, None], (1, number_candidates))
        for row, row_values in zip(rows, values):
            candidates[row] = row_values
        evaluated = np.array(cost_terms.map(number_candidates)(candidates, param))   # (number of cost terms, number of candidates)
        return evaluated.T - cost_at_optimum

    # 1) one slice per decision variable at time step k
    slices = []   # (title, row in the decision variables, values to try)
    for state in state_names:
        if state == "heading_angle":
            span = 2*np.pi   # shows that the heading cost is periodic
        else:
            span = 1.0
        row = decision_variable_row(definition, "states_except_initial", state_index[state], k - 1)   # states_except_initial starts at k=1
        slices.append((f"state {state} at k={k}", row, optimum[row] + np.linspace(-span, span, 201)))
    for control_input in input_names:
        row = decision_variable_row(definition, "control_inputs", input_index[control_input], k)
        slices.append((f"input {control_input} at k={k}", row, optimum[row] + np.linspace(-1.0, 1.0, 201)))
    if "slag_variable_static_obstacles" in definition.decision_variable_parts:
        row = decision_variable_row(definition, "slag_variable_static_obstacles", 0, 0)
        slices.append(("slack of the obstacle constraints", row, np.linspace(0.0, 0.1, 201)))

    columns = 3
    rows = int(np.ceil(len(slices) / columns))
    figure_slices, axes = plot.subplots(rows, columns, figsize=(14, 3.0 * rows), squeeze=False)
    for axis, (title, row, values) in zip(axes.ravel(), slices):
        changes = cost_change([row], values)
        axis.plot(values, changes.sum(axis=1), color="black", linewidth=2, label="objective (sum)")
        for index_term, term in enumerate(term_names):
            if np.ptp(changes[:, index_term]) > 1e-12:   # only terms that depend on this variable
                axis.plot(values, changes[:, index_term], "--", label=term)
        axis.axvline(optimum[row], color="grey", linewidth=1)
        axis.set_title(title, fontsize=10)
        axis.set_ylabel("cost change")
        axis.grid(True)
        axis.legend(fontsize=7)
    for axis in axes.ravel()[len(slices):]:
        axis.set_visible(False)
    figure_slices.suptitle(f"Objective function of '{mpc_args.mpc_problem}' ('{name}'): change of the cost terms when one decision variable leaves the optimum "
                           f"(grey line)\nthe other variables stay at the optimum; cost terms: {', '.join(term_names)}")
    figure_slices.tight_layout()

    # 2) landscape over the position at time step k
    x_row = decision_variable_row(definition, "states_except_initial", state_index["x"], k - 1)
    y_row = decision_variable_row(definition, "states_except_initial", state_index["y"], k - 1)
    x_values, y_values = np.meshgrid(optimum[x_row] + np.linspace(-1.5, 1.5, 121), optimum[y_row] + np.linspace(-1.5, 1.5, 121))
    total_change = cost_change([x_row, y_row], np.vstack([x_values.ravel(), y_values.ravel()])).sum(axis=1).reshape(x_values.shape)
    figure_landscape, axis = plot.subplots(figsize=(9, 8))
    mesh = axis.pcolormesh(x_values, y_values, total_change, cmap="viridis", shading="auto")
    plot.colorbar(mesh, ax=axis, label="change of the objective")
    axis.contour(x_values, y_values, total_change, levels=10, colors="white", linewidths=0.5)
    if scenario.obstacles:
        xs, ys, obstacle_values = vis.obstacle_function_grid(definition, param, scenario)
        axis.contour(xs, ys, obstacle_values, levels=[vis.obstacle_threshold(definition)], colors="red", linewidths=1.5)
        axis.plot([], [], color="red", label="limit of the obstacle constraint")
    axis.plot(scenario.global_plan[:, 0], scenario.global_plan[:, 1], color="lightgreen", linewidth=2, label="global plan")
    axis.plot(*references.points[:, k], "x", color="lime", markersize=12, markeredgewidth=3, label=f"reference point k={k}")
    axis.plot(optimum[x_row], optimum[y_row], "o", color="white", markersize=8, label=f"optimal position k={k}")
    axis.set_xlim(x_values.min(), x_values.max())
    axis.set_ylim(y_values.min(), y_values.max())
    axis.set_aspect("equal")
    axis.set_xlabel(f"x_{k} [m]")
    axis.set_ylabel(f"y_{k} [m]")
    axis.legend(loc="upper left", fontsize=8)
    axis.set_title(f"Objective function ('{name}') over the position at k={k}, all other decision variables at the optimum\n"
                   f"(the optimum is not the minimum of this landscape: the constraints, e.g. the kinematic model, hold it back)", fontsize=10)

    vis.show_or_save({f"objective_{name}_slices": figure_slices, f"objective_{name}_landscape": figure_landscape}, scenario_args.save)


if __name__ == "__main__":
    main()
