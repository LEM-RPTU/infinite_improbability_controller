from dataclasses import dataclass
import casadi as casadi
import sys
import argparse
import importlib
import os
import json
from dataclasses import asdict

def get_param(name):
  # value from the command line (the C++ controller passes all of them), otherwise the default that the component declares in get_additional_params()
  arg_parser = argparse.ArgumentParser()
  arg_parser.add_argument(f"--{name}", type=float, default=None)
  args, _ = arg_parser.parse_known_args()
  value = getattr(args, name)
  if value is None:
    defaults = get_mpc_components_parameters_information().default
    if name not in defaults:
      raise ValueError(f"Error: the parameter '{name}' is neither given on the command line nor declared by one of the selected mpc_components")
    value = defaults[name]
  return value



@dataclass
class mpcComponentsParametersInformation:
  default: dict
  description: dict


def get_mpc_components_parameters_information() -> mpcComponentsParametersInformation:
  components_params_info = mpcComponentsParametersInformation(default={}, description={})
  for module in get_mpc_components_module():
    module.get_additional_params(components_params_info)
  return components_params_info


def export_mpc_component_parameter_information():
  components_params_info = get_mpc_components_parameters_information()
  # abspath, not realpath: with 'colcon build --symlink-install' realpath would follow the installed
  # symlink back into src/, but the C++ controller reads the exported files from the install directory.
  directory_of_this_file = os.path.dirname(os.path.abspath(__file__))
  python_casadi_dir = os.path.abspath(os.path.join(directory_of_this_file, ".."))
  with open(os.path.join(python_casadi_dir, "mpc_components_parameters_imformations.json"), "w") as component_param_info_file:
    json.dump(asdict(components_params_info), component_param_info_file)
  # test with:
  # python3 mpc_components_utility.py export_mpc_component_parameter_information --mpc_components lqr_for_differential
  # python3 mpc_components_utility.py export_mpc_component_parameter_information --mpc_components lqr_for_differential lqr_for_ackermann


def get_mpc_component_list() -> list[str]:
  arg_parser = argparse.ArgumentParser()
  if('--mpc_components' not in sys.argv):
    raise Exception("Error: argument '--mpc_components' is not given")
  arg_parser.add_argument("--mpc_components", nargs='*', type=str, default=[]) # list of mpc_components (list of strings)
  args, _ = arg_parser.parse_known_args()
  return args.mpc_components


def get_mpc_components_module():
  components_modules = []
  component_list = get_mpc_component_list()
  sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))) # not clean, but only solution so far to make import work
  for component in component_list:
    try:
      components_modules.append(importlib.import_module("python_casadi.mpc_components."+component))
    except Exception as e:
      print(f"Error while importing the python modules corresponding to the mpc components. Maybe there is no file '{component}.py' in the folder 'python_casadi/mpc_components'.")
      raise e
  return components_modules


if __name__ == '__main__':
  function_name = sys.argv[1] # first argument (after the script file path) is the function name which should be export_time_discrete_model or export_kinematic_information
  globals()[function_name]()