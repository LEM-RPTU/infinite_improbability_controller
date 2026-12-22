#!/usr/bin/env python3
"""Stage A.1: the MPC follows the references from the global plan, with the kinematic model and its limits, without obstacles.

Exports 'kinematics_only.casadi' (see mpc_problem.create_mpc_cycle_function for its inputs and outputs).
For testing without ROS:
  python3 mpc_problems/kinematics_only.py --kinematic_type differential --use_rk4 --mpc_components lqr_for_differential
  python3 mpc_problems/kinematics_only.py --kinematic_type ackermann --use_rk4 --mpc_components lqr_for_ackermann
Parameters that are not given take their defaults (see parse_arguments, the kinematics and the mpc_components).
"""

import os
import sys
import argparse
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) # python_casadi/, for kinematics/, mpc_components/ and casadi_utility.py
from mpc_problems import mpc_problem
from mpc_problems.mpc_problem import MpcProblemDefinition


def define_mpc_problem(args: argparse.Namespace) -> MpcProblemDefinition:
    definition = mpc_problem.new_definition(args.kinematic_type, args.length_prediction_horizon, args.mpc_cycle_time, args.use_rk4)
    mpc_problem.add_kinematic_model_constraints(definition, args.state_const_tolerance)
    mpc_problem.add_kinematic_limits(definition)
    mpc_problem.add_mpc_components(definition)
    return definition


def parse_arguments() -> argparse.Namespace:
    # the kinematic parameters and the parameters of the mpc_components are read later (see kinematic.get_kinematic_params and mpc_components_utility.get_param)
    arg_parser = argparse.ArgumentParser(allow_abbrev=False)
    arg_parser.add_argument("--mpc_cycle_time",            type=float, default=0.5)
    arg_parser.add_argument("--use_rk4",                   action="store_true")
    arg_parser.add_argument("--use_max_cpu_time",          action="store_true")
    arg_parser.add_argument("--length_prediction_horizon", type=int,   default=15)
    arg_parser.add_argument("--state_const_tolerance",     type=float, default=1e-3)
    arg_parser.add_argument("--kinematic_type",            type=str,   default="differential")
    args, _ = arg_parser.parse_known_args()
    return args


if __name__ == "__main__":
    args = parse_arguments()
    mpc_problem.export(define_mpc_problem(args), args.use_max_cpu_time, mpc_problem.export_path(__file__))
