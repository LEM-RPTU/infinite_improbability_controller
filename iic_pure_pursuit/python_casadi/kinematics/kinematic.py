from dataclasses import dataclass
import casadi as casadi
import sys
import argparse
import importlib
import os
import json
from dataclasses import asdict

@dataclass
class KinematicInformation:
  name: str # has to correspond to file name
  description: str
  state_dimension: int
  input_dimension: int
  parameter_dimension: int
  state_index: dict
  input_index: dict
  parameter_index: dict # these kinematic parameters are used in the kinematic model AND / OR in the kinematic specific constraints
  parameter_defaults: dict
  parameter_description: dict # optional
  default_mpc_components: list[str]

  def print(self):
    print(f"Kinematic Model Information:")
    print(f"Name: {self.name}")
    print(f"Description: {self.description}")
    print(f"State Dimension: {self.state_dimension}")
    print(f"Input Dimension: {self.input_dimension}")
    print(f"States:")
    for key, value in self.state_index.items():
      print(f"State[{value}]: {key}")
    print(f"Inputs:")
    for key, value in self.input_index.items():
      print(f"Input[{value}]: {key}")
    print(f"Parameters:")
    for key, value in self.parameter_index.items():
      description = self.parameter_description.get(key, "undefined")
      print(f"Parameter[{value}]: {key} (default: {self.parameter_defaults[key]}) Description: {description})")


class TwistAsDict:
  linear_x: float
  linear_y: float
  linear_z: float
  angular_x: float
  angular_y: float
  angular_z: float
  def to_casadi(self):
    cmd_vel_as_casadi_mx = casadi.MX.zeros(6)
    cmd_vel_as_casadi_mx[0] = self.linear_x
    cmd_vel_as_casadi_mx[1] = self.linear_y
    cmd_vel_as_casadi_mx[2] = self.linear_z
    cmd_vel_as_casadi_mx[3] = self.angular_x
    cmd_vel_as_casadi_mx[4] = self.angular_y
    cmd_vel_as_casadi_mx[5] = self.angular_z
    return cmd_vel_as_casadi_mx



def get_time_discrete_model(continuous_ssm: casadi.Function, use_rk4: bool, kinematic_info: KinematicInformation) -> casadi.Function:
  # discrete-time State Space Model (SSM)
  state_k = casadi.SX.sym('state_k', kinematic_info.state_dimension)
  control_input_k = casadi.SX.sym('control_input_k', kinematic_info.input_dimension)
  parameters = casadi.SX.sym('parameters', kinematic_info.parameter_dimension)
  sample_time = casadi.SX.sym('sample_time', 1)
  if(use_rk4): # runge kutta 4
    k1 = continuous_ssm(state_k                       , control_input_k, parameters)
    k2 = continuous_ssm(state_k + (sample_time/2) * k1, control_input_k, parameters)
    k3 = continuous_ssm(state_k + (sample_time/2) * k2, control_input_k, parameters)
    k4 = continuous_ssm(state_k +  sample_time    * k3, control_input_k, parameters)
    state_kp1 = state_k + (sample_time/6) * (k1 + 2*k2 + 2*k3 + k4)
  else: # euler method
    state_kp1 = state_k + sample_time * continuous_ssm(state_k, control_input_k, parameters)
  discrete_ssm = casadi.Function('discrete_ssm', [state_k, control_input_k, sample_time, parameters], [state_kp1])
  return discrete_ssm


def export_kinematic_information():
  chosen_kinematic_module = get_kinematic_python_module()
  kinematic_info:KinematicInformation = chosen_kinematic_module.get_kinematic_information()
  # abspath, not realpath: with 'colcon build --symlink-install' realpath would follow the installed
  # symlink back into src/, but the C++ controller reads the exported files from the install directory.
  directory_of_this_file = os.path.dirname(os.path.abspath(__file__))
  python_casadi_dir = os.path.abspath(os.path.join(directory_of_this_file, ".."))
  with open(os.path.join(python_casadi_dir, "kinematic_information.json"), "w") as kinematic_information_file:
    json.dump(asdict(kinematic_info), kinematic_information_file)
  # tested with:
  # python3 kinematic.py export_kinematic_information --kinematic_type differential
  # python3 kinematic.py export_kinematic_information --kinematic_type ackermann


def export_time_discrete_model():
  chosen_kinematic_module = get_kinematic_python_module()
  arg_parser = argparse.ArgumentParser()
  arg_parser.add_argument("--use_rk4", action="store_true")
  args, _ = arg_parser.parse_known_args()
  time_discrete_model:casadi.Function = chosen_kinematic_module.get_time_discrete_model(args.use_rk4)
  # abspath, not realpath: with 'colcon build --symlink-install' realpath would follow the installed
  # symlink back into src/, but the C++ controller reads the exported files from the install directory.
  directory_of_this_file = os.path.dirname(os.path.abspath(__file__))
  python_casadi_dir = os.path.abspath(os.path.join(directory_of_this_file, ".."))
  time_discrete_model.save(os.path.join(python_casadi_dir, "time_discrete_model.casadi"))
  # tested with:
  # python3 kinematic.py export_time_discrete_model --kinematic_type differential --use_rk4    # for using runge kutta 4
  # python3 kinematic.py export_time_discrete_model --kinematic_type differential              # for using euler method (seems to work, since file size is smaller)
  # python3 kinematic.py export_time_discrete_model --kinematic_type ackermann --use_rk4
  # python3 kinematic.py export_time_discrete_model --kinematic_type ackermann


# TODO: function for exporting casadi.Function calculate_cmd_vel


def get_kinematic_params(kinematic_info: KinematicInformation) -> tuple[casadi.DM, dict]:
  # values from the command line (the C++ controller passes all of them), otherwise the defaults of the kinematic
  params_as_dm = casadi.DM.zeros(kinematic_info.parameter_dimension)
  params_as_dict = dict()
  arg_parser = argparse.ArgumentParser(allow_abbrev=False)
  for param_name in kinematic_info.parameter_index:
    arg_parser.add_argument("--"+param_name, type=float, default=kinematic_info.parameter_defaults[param_name])
  args, _ = arg_parser.parse_known_args()
  for param_name, param_index in kinematic_info.parameter_index.items():
    params_as_dm[param_index] = getattr(args, param_name)
    params_as_dict[param_name] = getattr(args, param_name)
  return params_as_dm, params_as_dict


def get_kinematic_type() -> str:
  arg_parser = argparse.ArgumentParser()
  arg_parser.add_argument("--kinematic_type", type=str, default="not_given")
  args, _ = arg_parser.parse_known_args()
  if(args.kinematic_type == "not_given"):
    print("Error: No kinematic type given.")
    raise AttributeError("No kinematic type given.")
  return args.kinematic_type

def get_kinematic_python_module():
  try:
    kinematic_type = get_kinematic_type()
    return importlib.import_module(kinematic_type)
  except Exception as e:
    print(f"Error while importing the module for the kinematic_type. Maybe there is no file '{kinematic_type}.py' in the folder 'python_casadi/kinematics'.")
    raise e
  


if __name__ == '__main__':
  function_name = sys.argv[1] # first argument (after the script file path) is the function name which should be export_time_discrete_model or export_kinematic_information
  globals()[function_name]()