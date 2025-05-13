from dataclasses import dataclass
import casadi as casadi

@dataclass
class KinematicInformation:
  name: str # has to correspond to file name
  description: str
  state_dimension: int
  input_dimension: int
  parameter_dimension: int
  state_index: dict
  input_index: dict
  parameter_index: dict
  parameter_defaults: dict
  parameter_description: dict # optional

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