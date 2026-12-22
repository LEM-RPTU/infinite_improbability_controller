#!/usr/bin/env python3
"""Visualizes every constraint (glb <= g <= gub) at the solution of one MPC cycle (--mpc_problem, see visualization_utility.py).

The constraints are grouped by their label (see MpcProblemDefinition.constraint_labels), so constraints added later
(e.g. by a new kinematic or mpc_component) show up here without changing this script:
  1) the kinematic model x_{k+1} = f(x_k, u_k): equality constraints, softened to +/- state_const_tolerance
  2) all other constraints over the time step k with their lower and upper bounds (kinematic limits, obstacles, ...)
  3) only for problems with obstacles: the obstacle constraint in the x-y plane, the obstacle function and its limit,
     with the predicted trajectory

Examples:
  python3 plot_constraints.py --kinematic_type differential --use_rk4
  python3 plot_constraints.py --kinematic_type ackermann --use_rk4 --max_steering_angular_velocity 0.5
  python3 plot_constraints.py --mpc_problem create_mpc_problem --kinematic_type differential --use_rk4
"""

import argparse
import numpy as np
import matplotlib.pyplot as plot
import visualization_utility as vis


def group_constraints_by_name(definition, constraint_values) -> dict:
    # name -> (k, value, lower bound, upper bound), in the order in which the constraints were added
    groups = {}
    for (name, k), value, lower, upper in zip(definition.constraint_labels, constraint_values, definition.glb, definition.gub):
        groups.setdefault(name, []).append((k, value, lower, upper))
    return {name: tuple(np.array(column) for column in zip(*rows)) for name, rows in groups.items()}


def main():
    arg_parser = argparse.ArgumentParser(allow_abbrev=False)
    vis.add_scenario_arguments(arg_parser)
    scenario_args, _ = arg_parser.parse_known_args()
    definition, mpc_args = vis.load_mpc_problem()
    scenario = vis.create_scenario(definition, scenario_args)
    references = vis.compute_references(definition, scenario)
    param = vis.pack_param(definition, scenario, references)
    solution = vis.solve_one_cycle(definition, param, scenario.initial_state)
    constraint_values, _ = vis.evaluate_problem(definition, solution.decision_variables, param)
    groups = group_constraints_by_name(definition, constraint_values)
    model_groups = {name: group for name, group in groups.items() if name.startswith("kinematic model")}
    other_groups = {name: group for name, group in groups.items() if not name.startswith("kinematic model")}
    name = definition.kinematic_information.name
    status = solution.solver_stats["return_status"]

    # 1) kinematic model: how well the optimal states follow x_{k+1} = f(x_k, u_k)
    figure_model, axis = plot.subplots(figsize=(9, 4.5))
    for group_name, (ks, values, lower, upper) in model_groups.items():
        axis.semilogy(ks, np.maximum(np.abs(values), 1e-16), "o-", markersize=3, label=group_name.replace("kinematic model: ", ""))
    axis.axhline(mpc_args.state_const_tolerance, color="red", linestyle="--", label=f"state_const_tolerance = {mpc_args.state_const_tolerance:g}")
    axis.set_xlabel("time step k")
    axis.set_ylabel("|x_k - f(x_{k-1}, u_{k-1})|")
    axis.set_title(f"Kinematic model '{name}' as constraints ({status}): deviation of the optimal states from the model")
    axis.grid(True, which="both")
    axis.legend(fontsize=8)
    figure_model.tight_layout()

    # 2) every other constraint over k, with its bounds
    columns = 2
    rows = int(np.ceil(len(other_groups) / columns))
    figure_limits, axes = plot.subplots(rows, columns, figsize=(12, 2.8 * rows), sharex=True, squeeze=False)
    for axis, (group_name, (ks, values, lower, upper)) in zip(axes.ravel(), other_groups.items()):
        axis.plot(ks, values, "o-", markersize=3, label="value at the optimum")
        for bound, label in ((lower, "lower bound"), (upper, "upper bound")):
            if np.all(np.isfinite(bound)):
                axis.plot(ks, bound, "--", color="red", label=label)
        violated = (values < lower - 1e-6) | (values > upper + 1e-6)
        if np.any(violated):
            axis.plot(ks[violated], values[violated], "o", color="red", label="violated")
        axis.set_title(group_name, fontsize=10)
        axis.grid(True)
    for axis in axes.ravel()[len(other_groups):]:
        axis.set_visible(False)
    for axis in axes[-1]:
        axis.set_xlabel("time step k")
    figure_limits.legend(*axes[0, 0].get_legend_handles_labels(), loc="upper right", fontsize=8)
    figure_limits.suptitle(f"Constraints of '{mpc_args.mpc_problem}' ('{name}', {status}) at the optimum, with their bounds")
    figure_limits.tight_layout()

    figures = {f"constraints_{name}_kinematic_model": figure_model, f"constraints_{name}_bounds": figure_limits}

    # 3) the obstacle constraint in the x-y plane (only for problems with obstacles)
    if definition.obstacle_function is not None:
        figure_map, axis = plot.subplots(figsize=(9, 8))
        vis.plot_scenario(axis, definition, scenario, references, param)
        vis.plot_trajectory(axis, definition, solution.states, "predicted trajectory (optimal states)")
        axis.set_xlim(-1.0, 4.5)
        axis.set_ylim(-1.0, 4.0)
        axis.legend(loc="upper left", fontsize=8)
        figure_map.suptitle(f"Obstacle constraint: obstacle function(position_k) - slack <= {vis.obstacle_threshold(definition)} for k = 1 ... N\n"
                            f"(sigmoid_scaling_const = {mpc_args.sigmoid_scaling_const:g}, slack at the optimum = {solution.slack:.3g})")
        figures[f"constraints_{name}_obstacles"] = figure_map

    vis.show_or_save(figures, scenario_args.save)


if __name__ == "__main__":
    main()
