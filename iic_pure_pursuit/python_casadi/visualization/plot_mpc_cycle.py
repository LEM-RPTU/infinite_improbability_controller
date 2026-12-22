#!/usr/bin/env python3
"""Visualizes one solved MPC cycle in a test scenario (--mpc_problem, see visualization_utility.py).

The robot starts next to a global plan (straight, 90 degree left turn, straight); for problems with obstacles, a box partly blocks it.
Shown are the reference points, the predicted trajectory, the states and inputs over the prediction horizon, and how the
solver (IPOPT) found the solution: feasibility, optimality and step sizes per iteration, and where the time went.
The same cycle is also solved with the exported 'mpc_cycle_func' (the function the C++ controller loads) to check that
both give the same result.

Examples:
  python3 plot_mpc_cycle.py --kinematic_type differential --use_rk4
  python3 plot_mpc_cycle.py --kinematic_type ackermann --use_rk4 --max_steering_angular_velocity 0.5
  python3 plot_mpc_cycle.py --mpc_problem create_mpc_problem --kinematic_type differential --use_rk4
"""

import argparse
import numpy as np
import matplotlib.pyplot as plot
import visualization_utility as vis


# IPOPT's default termination tolerances (create_solver does not change them)
IPOPT_CONSTR_VIOL_TOL = 1e-4   # largest constraint violation of an accepted solution
IPOPT_DUAL_INF_TOL = 1.0       # largest dual infeasibility (gradient of the Lagrangian) of an accepted solution
IPOPT_TOL = 1e-8               # overall (scaled) optimality error


def largest_constraint_violation(definition, constraint_values) -> float:
    # max over all rows of g of how far it lies outside [glb, gub], computed from the solution (not reported by IPOPT)
    lower = np.array(definition.glb, dtype=float)
    upper = np.array(definition.gub, dtype=float)
    return float(max(0.0, np.max(lower - constraint_values), np.max(constraint_values - upper)))


def without_zeros(values) -> np.ndarray:
    # for log axes: exact zeros (e.g. at the initial guess) are left out instead of squashing the axis
    values = np.array(values, dtype=float)
    return np.where(values > 0.0, values, np.nan)


def plot_solver_progress(definition, solution, constraint_values, mpc_problem_name: str):
    """How IPOPT found the solution: one value per iteration (iteration 0 is the initial guess), and the time split.

    IPOPT is an interior point method: every iteration is a Newton step on the barrier problem (the inequality constraints
    become a log barrier weighted by mu, and mu is lowered until it is ~0), followed by a line search (step sizes alpha).
    """
    stats = solution.solver_stats
    iterations = stats["iterations"]
    k = np.arange(len(iterations["obj"]))
    violation = largest_constraint_violation(definition, constraint_values)
    feasible = violation <= IPOPT_CONSTR_VIOL_TOL

    figure, axes = plot.subplots(2, 4, figsize=(19, 9), constrained_layout=True)
    axis = axes[0, 0]
    axis.semilogy(k, without_zeros(iterations["inf_pr"]), "o-", markersize=3)
    axis.axhline(IPOPT_CONSTR_VIOL_TOL, color="red", linestyle="--", label=f"accepted below {IPOPT_CONSTR_VIOL_TOL:g} (IPOPT default)")
    axis.set_title("feasibility: largest constraint violation\n(primal infeasibility inf_pr)", fontsize=10)
    axis.legend(fontsize=8)

    axis = axes[0, 1]
    axis.semilogy(k, without_zeros(iterations["inf_du"]), "o-", markersize=3)
    axis.axhline(IPOPT_TOL, color="red", linestyle="--", label=f"overall tolerance {IPOPT_TOL:g} (IPOPT default, scaled)")
    axis.set_title("optimality: gradient of the Lagrangian\n(dual infeasibility inf_du)", fontsize=10)
    axis.legend(fontsize=8)

    axis = axes[0, 2]
    axis.plot(k, iterations["obj"], "o-", markersize=3)
    if min(iterations["obj"]) > 0.0:
        axis.set_yscale("log")
    axis.set_title("objective function", fontsize=10)

    axis = axes[0, 3]
    axis.semilogy(k, iterations["mu"], "o-", markersize=3)
    axis.set_title("barrier parameter mu\n(weight of the log barrier of the inequality constraints)", fontsize=10)

    axis = axes[1, 0]
    axis.plot(k, iterations["alpha_pr"], "o-", markersize=3, label="alpha_pr (primal: states, inputs)")
    axis.plot(k, iterations["alpha_du"], "s--", markersize=3, label="alpha_du (dual: multipliers)")
    axis.set_ylim(-0.05, 1.05)
    axis.set_title("step size of the line search\n(1 = full Newton step)", fontsize=10)
    axis.legend(fontsize=8)

    axis = axes[1, 1]
    axis.semilogy(k, without_zeros(iterations["d_norm"]), "o-", markersize=3, label="step length ||d|| (largest entry)")
    regularization = np.array(iterations["regularization_size"])
    if np.any(regularization > 0):
        axis.semilogy(k, without_zeros(regularization), "s--", markersize=3, label="Hessian regularization (> 0: not convex there)")
    axis.set_title("Newton step", fontsize=10)
    axis.legend(fontsize=8)

    for axis in axes.ravel()[:6]:
        axis.set_xlabel("iteration")
        axis.grid(True, which="both")

    # where the time went: evaluating the casadi functions vs. IPOPT itself (mostly solving the linear system of each Newton step)
    axis = axes[1, 2]
    evaluations = {"objective f": "nlp_f", "constraints g": "nlp_g", "gradient of f": "nlp_grad_f",
                   "Jacobian of g": "nlp_jac_g", "Hessian of Lagrangian": "nlp_hess_l"}
    times = {label: stats.get(f"t_wall_{key}", 0.0) for label, key in evaluations.items()}
    calls = {label: stats.get(f"n_call_{key}", 0) for label, key in evaluations.items()}
    times["IPOPT itself"] = max(0.0, solution.solve_time - sum(times.values()))   # linear systems of the Newton steps, line search, ...
    labels = list(times)
    bars = axis.barh(labels, [1e3 * times[label] for label in labels])
    axis.bar_label(bars, labels=[f"{1e3*times[label]:.2f} ms" + (f" ({calls[label]} calls)" if label in calls else "") for label in labels], fontsize=8)
    axis.invert_yaxis()
    axis.set_xlim(0, 1.35e3 * max(times.values()))
    axis.set_xlabel("wall time [ms]")
    axis.set_title(f"time of the solve: {1e3*solution.solve_time:.1f} ms in total\n"
                   "(IPOPT itself: linear systems of the Newton steps, line search, setup)", fontsize=10)
    axis.grid(True, axis="x")

    # summary
    axis = axes[1, 3]
    axis.axis("off")
    budget = definition.sample_time
    summary = [
        ("solver status", stats["return_status"]),
        ("success", str(stats["success"])),
        ("feasible", str(feasible)),
        ("  largest violation", f"{violation:.1e} (accepted: {IPOPT_CONSTR_VIOL_TOL:g})"),
        ("iterations", str(stats["iter_count"])),
        ("solve time", f"{1e3*solution.solve_time:.1f} ms"),
        ("  of the cycle time", f"{100*solution.solve_time/budget:.1f} % of {budget:g} s"),
        ("decision variables", str(definition.decision_variables.size1())),
        ("constraints", str(definition.g.size1())),
        ("objective at the end", f"{iterations['obj'][-1]:.4g}"),
    ]
    if solution.slack is not None:
        summary.append(("obstacle slack", f"{solution.slack:.3g}"))
    width = max(len(label) for label, _ in summary)
    axis.text(0.0, 1.0, "\n".join(f"{label + ':':<{width + 1}} {value}" for label, value in summary),
              family="monospace", fontsize=10, va="top", transform=axis.transAxes)
    axis.set_title("summary", fontsize=10)

    figure.suptitle(f"How IPOPT solved the MPC cycle of '{mpc_problem_name}' ('{definition.kinematic_information.name}'): "
                    f"{stats['return_status']} after {stats['iter_count']} iterations, {1e3*solution.solve_time:.1f} ms")
    return figure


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
    stats = solution.solver_stats
    print(f"solver: {stats['return_status']} after {stats['iter_count']} iterations, {solution.solve_time*1e3:.1f} ms")

    # the exported function (what the C++ controller loads) must give the same result
    exported_states, cmd_vel = vis.solve_with_exported_function(definition, mpc_args, scenario, references)
    difference = np.abs(exported_states - solution.states).max()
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
    figure_map.suptitle(f"One MPC cycle of '{mpc_args.mpc_problem}', kinematic '{name}'\n{stats['return_status']} after {stats['iter_count']} iterations "
                   f"({solution.solve_time*1e3:.0f} ms), cmd_vel: v = {cmd_vel[0]:.3f} m/s, \u03c9 = {cmd_vel[5]:.3f} rad/s")

    # 2) states and inputs over the prediction horizon, with their references
    # the reference headings are in [0, 2pi) (like in references_to_mpc.cpp), the optimal heading is continuous. The cost only
    # depends on sin^2(difference / 2), which is periodic with 2pi, so each reference is shown shifted by the multiple of 2pi
    # that brings it closest to the optimal heading (e.g. 6.23 rad is shown as -0.05 rad when the optimal heading is near 0)
    optimal_heading = solution.states[index["heading_angle"]]
    reference_heading = references.heading_angles[0]
    reference_heading = reference_heading + 2*np.pi * np.round((optimal_heading - reference_heading) / (2*np.pi))
    references_of_state = {   # state name -> reference that the cost function compares it with
        "x": references.points[0], "y": references.points[1],
        "heading_angle": reference_heading, "linear_velocity": references.velocities[0]}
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

    # 3) how the solver found the solution
    figure_solver = plot_solver_progress(definition, solution, constraint_values, mpc_args.mpc_problem)

    vis.show_or_save({f"mpc_cycle_{name}_map": figure_map, f"mpc_cycle_{name}_horizon": figure_horizon, f"mpc_cycle_{name}_solver": figure_solver},
                     scenario_args.save)


if __name__ == "__main__":
    main()
