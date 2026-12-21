#!/usr/bin/env python3
"""Visualizes one solved MPC cycle of create_mpc_problem.py in a test scenario.

The robot starts next to a global plan (straight, 90 degree left turn, straight) that is partly blocked by an obstacle.
Shown are the reference points, the predicted trajectory, the states and inputs over the prediction horizon, the value of
every cost term and the solver's statistics. The same cycle is also solved with the exported 'mpc_cycle_func' (the
function the C++ controller loads) to check that both give the same result.

Examples:
  python3 plot_mpc_cycle.py --kinematic_type differential --use_rk4
  python3 plot_mpc_cycle.py --kinematic_type ackermann --use_rk4 --axis_distance 0.32 --max_steering_angle 0.5
"""

import argparse
import numpy as np
import matplotlib.pyplot as plot
import create_mpc_problem
import visualization_utility as vis


def main():
    arg_parser = argparse.ArgumentParser(allow_abbrev=False)
    vis.add_scenario_arguments(arg_parser)
    scenario_args, _ = arg_parser.parse_known_args()
    definition, mpc_args = vis.load_mpc_problem()
    scenario = vis.create_scenario(definition, scenario_args)
    references = vis.compute_references(definition, scenario)
    param = vis.pack_param(definition, scenario, references)

    solution = vis.solve_one_cycle(definition, param, scenario.initial_state)
    constraint_values, cost_values = vis.evaluate_problem(definition, solution.decision_variables, param)
    stats = solution.solver_stats
    print(f"solver: {stats['return_status']} after {stats['iter_count']} iterations, {solution.solve_time*1e3:.1f} ms")

    # the exported function (what the C++ controller loads) must give the same result
    mpc_cycle_func = create_mpc_problem.create_mpc_cycle_function(definition, create_mpc_problem.create_solver(definition, mpc_args.use_max_cpu_time))
    inequality_matrix, obstacles_are_on, edges_are_on = vis.obstacle_inequalities(definition, scenario.obstacles)
    states_ig = np.tile(scenario.initial_state[:, None], (1, definition.N + 1))
    inputs_ig = np.zeros(solution.control_inputs.shape)
    exported = mpc_cycle_func(scenario.initial_state, references.points, references.velocities, states_ig, inputs_ig, references.weight_k,
                              inequality_matrix, obstacles_are_on, edges_are_on, references.heading_angles)
    difference = np.abs(np.array(exported[1]) - solution.states).max()
    cmd_vel = np.array(exported[4]).ravel()
    print(f"exported mpc_cycle_func vs. direct solve: largest difference of the predicted states {difference:.2e}")
    print(f"cmd_vel of the exported function: linear.x = {cmd_vel[0]:.3f} m/s, angular.z = {cmd_vel[5]:.3f} rad/s")

    N = definition.N
    k_states = np.arange(N + 1)
    state_names = vis.state_names(definition)
    input_names = vis.input_names(definition)
    index = definition.kinematic_information.state_index
    name = definition.kinematic_information.name

    # 1) the scenario and the predicted trajectory
    figure_map, axis = plot.subplots(figsize=(9, 8))
    vis.plot_scenario(axis, definition, scenario, references, param)
    vis.plot_trajectory(axis, definition, solution.states, "predicted trajectory (optimal states)")
    axis.set_xlim(-1.0, 4.5)
    axis.set_ylim(-1.0, 4.0)
    axis.legend(loc="upper left", fontsize=8)
    figure_map.suptitle(f"One MPC cycle, kinematic '{name}'\n{stats['return_status']} after {stats['iter_count']} iterations "
                   f"({solution.solve_time*1e3:.0f} ms), cmd_vel: v = {cmd_vel[0]:.3f} m/s, \u03c9 = {cmd_vel[5]:.3f} rad/s")

    # 2) states and inputs over the prediction horizon, with their references
    references_of_state = {   # state name -> reference that the cost function compares it with
        "x": references.points[0], "y": references.points[1],
        "heading_angle": references.heading_angles[0], "linear_velocity": references.velocities[0]}
    names = state_names + input_names
    columns = 2
    rows = int(np.ceil(len(names) / columns))
    figure_horizon, axes = plot.subplots(rows, columns, figsize=(12, 2.6 * rows), sharex=True)
    for axis, variable in zip(axes.ravel(), names):
        if variable in index:
            axis.plot(k_states, solution.states[index[variable]], "o-", markersize=3, label="optimal")
            if variable in references_of_state:
                axis.plot(k_states, references_of_state[variable], "x--", color="green", label="reference")
            axis.set_title(f"state: {variable}")
        else:
            axis.step(k_states, vis.step_values(solution.control_inputs[definition.kinematic_information.input_index[variable]]), where="post", label="optimal")
            axis.set_title(f"input: {variable}")
        axis.grid(True)
        axis.legend(fontsize=8)
    for axis in axes.ravel()[len(names):]:
        axis.set_visible(False)
    for axis in axes[-1]:
        axis.set_xlabel("time step k")
    figure_horizon.suptitle(f"Prediction horizon (N = {N}, {definition.sample_time:g} s per step): states and inputs")
    figure_horizon.tight_layout()

    # 3) value of every cost term
    figure_cost, axis = plot.subplots(figsize=(8, 4))
    term_names = list(cost_values)
    values = [cost_values[term] for term in term_names]
    bars = axis.barh(term_names, values)
    axis.bar_label(bars, labels=[f"{value:.3g}" for value in values])
    if min(values) > 0.0:
        axis.set_xscale("log")   # the terms differ by orders of magnitude
    axis.set_xlabel("value at the optimum")
    axis.set_title(f"Cost terms (objective = sum = {sum(values):.4g}); slack of the obstacle constraints = {solution.slack:.3g}")
    axis.grid(True, axis="x")
    figure_cost.tight_layout()

    vis.show_or_save({f"mpc_cycle_{name}_map": figure_map, f"mpc_cycle_{name}_horizon": figure_horizon, f"mpc_cycle_{name}_cost": figure_cost},
                     scenario_args.save)


if __name__ == "__main__":
    main()
