#!/usr/bin/env python3
"""Visualizes the kinematic model (kinematics/<kinematic_type>.py) without any constraints: an open-loop simulation.

Every input is held at --inputs for --input_duration seconds, then set to zero. The model is integrated with the MPC's
sample time, once with the Euler method and once with Runge-Kutta 4, and compared with a fine-step simulation that is
close to the exact solution. This shows what the model does and how large the discretization error is.

Examples:
  python3 plot_kinematics.py --kinematic_type differential
  python3 plot_kinematics.py --kinematic_type ackermann --axis_distance 0.32 --inputs 0.2 0.15
"""

import argparse
import importlib
import numpy as np
import matplotlib.pyplot as plot
from visualization_utility import show_or_save   # first: it makes python_casadi/ importable
from mpc_problems import kinematics_only
from kinematics.kinematic import get_kinematic_params


def simulate(discrete_ssm, kinematic_params, initial_state, input_profile, simulation_time, time_step):
    times = np.arange(0.0, simulation_time + 1e-9, time_step)
    states = [np.array(initial_state)]
    inputs = []
    for time in times[:-1]:
        control_input = input_profile(time)
        inputs.append(control_input)
        states.append(np.array(discrete_ssm(states[-1], control_input, time_step, kinematic_params)).ravel())
    return times, np.array(states).T, np.array(inputs).T


def main():
    arg_parser = argparse.ArgumentParser(allow_abbrev=False)
    arg_parser.add_argument("--inputs", type=float, nargs="+", default=None, help="value of every input while it is applied (default: 0.2 each)")
    arg_parser.add_argument("--input_duration", type=float, default=2.0, help="the inputs are applied for this time, then they are zero [s]")
    arg_parser.add_argument("--simulation_time", type=float, default=10.0, help="[s]")
    arg_parser.add_argument("--save", type=str, default="", help="save the figures as PNG into this directory instead of showing them")
    args, _ = arg_parser.parse_known_args()
    mpc_args = kinematics_only.parse_arguments()   # kinematic_type, mpc_cycle_time

    kinematic_module = importlib.import_module(f"kinematics.{mpc_args.kinematic_type}")
    kinematic_info = kinematic_module.get_kinematic_information()
    kinematic_params, kinematic_params_as_dict = get_kinematic_params(kinematic_info)
    kinematic_info.print()
    print(f"kinematic parameters: {kinematic_params_as_dict}")
    state_names = sorted(kinematic_info.state_index, key=kinematic_info.state_index.get)
    input_names = sorted(kinematic_info.input_index, key=kinematic_info.input_index.get)

    input_values = np.array(args.inputs if args.inputs else [0.2] * kinematic_info.input_dimension)
    def input_profile(time):
        return input_values if time < args.input_duration else np.zeros_like(input_values)
    initial_state = np.zeros(kinematic_info.state_dimension)
    sample_time = mpc_args.mpc_cycle_time

    simulations = {   # label -> (times, states, inputs), the first one is the reference for the others
        f"fine steps (RK4, {sample_time/100:g} s)": simulate(kinematic_module.get_time_discrete_model(True), kinematic_params, initial_state, input_profile, args.simulation_time, sample_time/100),
        f"Euler, MPC sample time {sample_time:g} s": simulate(kinematic_module.get_time_discrete_model(False), kinematic_params, initial_state, input_profile, args.simulation_time, sample_time),
        f"RK4, MPC sample time {sample_time:g} s": simulate(kinematic_module.get_time_discrete_model(True), kinematic_params, initial_state, input_profile, args.simulation_time, sample_time),
    }
    styles = ["-", "o--", "x:"]

    # path in the x-y plane
    figure_path, axis = plot.subplots(figsize=(8, 7))
    for (label, (times, states, _)), style in zip(simulations.items(), styles):
        x, y, heading = (states[kinematic_info.state_index[name]] for name in ("x", "y", "heading_angle"))
        axis.plot(x, y, style, markersize=4, label=label)
    times, states, _ = list(simulations.values())[0]
    every_second = slice(None, None, int(round(1.0 / (times[1] - times[0]))))
    x, y, heading = (states[kinematic_info.state_index[name]][every_second] for name in ("x", "y", "heading_angle"))
    axis.quiver(x, y, np.cos(heading), np.sin(heading), scale=25, width=0.004, label="heading (every second)")
    axis.set_aspect("equal")
    axis.set_xlabel("x [m]")
    axis.set_ylabel("y [m]")
    axis.set_title(f"Kinematic model '{kinematic_info.name}': open-loop path (no constraints)\n"
                   f"inputs {dict(zip(input_names, input_values))} for {args.input_duration:g} s, then 0")
    axis.grid(True)
    axis.legend()

    # every state and input over time
    names = state_names + input_names
    columns = 2
    rows = int(np.ceil(len(names) / columns))
    figure_time, axes = plot.subplots(rows, columns, figsize=(12, 2.6 * rows), sharex=True)
    for axis, name in zip(axes.ravel(), names):
        for (label, (times, states, inputs)), style in zip(simulations.items(), styles):
            if name in kinematic_info.state_index:
                axis.plot(times, states[kinematic_info.state_index[name]], style, markersize=4, label=label)
            else:
                axis.step(times[:-1], inputs[kinematic_info.input_index[name]], where="post", label=label)
        kind = "state" if name in kinematic_info.state_index else "input"
        axis.set_title(f"{kind}: {name}")
        axis.grid(True)
    for axis in axes.ravel()[len(names):]:
        axis.set_visible(False)
    for axis in axes[-1]:
        axis.set_xlabel("time [s]")
    axes.ravel()[0].legend()
    figure_time.suptitle(f"Kinematic model '{kinematic_info.name}': states and inputs over time")
    figure_time.tight_layout()

    show_or_save({f"kinematics_{kinematic_info.name}_path": figure_path, f"kinematics_{kinematic_info.name}_over_time": figure_time}, args.save)


if __name__ == "__main__":
    main()
