import casadi as casadi
import os, sys
try:
  from kinematics.kinematic import KinematicInformation
except:
  from ..kinematics.kinematic import KinematicInformation
try:
  from mpc_components.mpc_components_utility import get_param, mpcComponentsParametersInformation
except:
  sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))) # not clean, but only solution so far to make import work
  from python_casadi.mpc_components.mpc_components_utility import get_param, mpcComponentsParametersInformation



def get_additional_params(components_params_info: mpcComponentsParametersInformation):
  component_name = os.path.basename(__file__).split('.')[0]
  # ---------------------------------------------------------------------------------------
  # Start of: Define the parameters, that are specific to this component of the mpc problem
  # ---------------------------------------------------------------------------------------
  components_params_info.default[component_name+".w_pos"]     = 100.0
  components_params_info.default[component_name+".w_heading"] = 10.0
  components_params_info.default[component_name+".w_lin_vel"] = 10.0
  components_params_info.default[component_name+".w_lin_acc"] = 1.0e+4
  components_params_info.default[component_name+".w_steer_ang_vel"] = 10.0
  components_params_info.description[component_name+".w_pos"]     = "weight on deviation of position"
  components_params_info.description[component_name+".w_heading"] = "weight on deviation of heading"
  components_params_info.description[component_name+".w_lin_vel"] = "weight on deviation of linear velocity"
  components_params_info.description[component_name+".w_lin_acc"] = "weight on linear acceleration"
  components_params_info.description[component_name+".w_steer_ang_vel"] = "weight on steering angular velocity"
  # ---------------------------------------------------------------------------------------
  # End of: Define the parameters, that are specific to this component of the mpc problem
  # ---------------------------------------------------------------------------------------



def appand_to_mpc_definition(
      kinematic_params_as_dict:dict,
      N:int,
      inputs_for_creating_mpc_components:dict,
      cost_and_constraints:dict,
      kinematic_info:KinematicInformation) -> bool:
  component_name = os.path.basename(__file__).split('.')[0]
  try:
    cost:casadi.SX = cost_and_constraints['cost']
    g:casadi.SX = cost_and_constraints['g']
    glb:list = cost_and_constraints['glb']
    gub:list = cost_and_constraints['gub']    
    states = inputs_for_creating_mpc_components["states"]
    control_inputs = inputs_for_creating_mpc_components["control_inputs"]
    reference_points = inputs_for_creating_mpc_components["reference_points"]
    reference_velocities = inputs_for_creating_mpc_components["reference_velocities"]
    reference_heading_angles = inputs_for_creating_mpc_components["reference_heading_angles"]
    weight_k = inputs_for_creating_mpc_components["weight_k"]

    # --------------------------------------------------------------------------------
    # Here starts the part for your individual extension to the MPC problem definition
    # --------------------------------------------------------------------------------
    if(kinematic_info.name != "ackermann"):
      raise ValueError(f"Error: The mpc_component 'lqr_for_ackermann' is only compatible with the kinematic_type 'ackermann', but you chose '{kinematic_info.name}'")
    w_pos = get_param(component_name+".w_pos")
    w_heading = get_param(component_name+".w_heading")
    w_lin_vel = get_param(component_name+".w_lin_vel")
    w_lin_acc = get_param(component_name+".w_lin_acc")
    w_steer_ang_vel = get_param(component_name+".w_steer_ang_vel")

    ref_states = casadi.vertcat(reference_points, reference_heading_angles, reference_velocities, casadi.SX.zeros(1, N+1))
    def Q(k):
      q = casadi.diag(casadi.SX([w_pos, w_pos, w_heading, w_lin_vel, 0]))
      q[0,0] *= weight_k[k]
      q[1,1] *= weight_k[k]
      return q
    def get_state_error(k):
      state_error_k = states[:,k]-ref_states[:,k]
      heading_error_angle = state_error_k[2,0]
      heading_error_quaternion_z = casadi.sin(heading_error_angle / 2.0)
      state_error_k[2,0] = heading_error_quaternion_z # because the corresponding part of the cost funtion has to be periodic with 2pi (remember: (sin(angle))^2 is periodic with 1pi)
      return state_error_k
    R = casadi.diag(casadi.SX([w_lin_acc, w_steer_ang_vel]))
    S = Q(N)
    cost += control_inputs[:,0].T @ R @ control_inputs[:,0] 
    # states[:,0] is a const -> no reason to include in optimization
    for k in range(1, N): # k = 1 ... N-1
      state_error_k = get_state_error(k)
      cost += (state_error_k.T @ Q(k) @ state_error_k +
              control_inputs[:,k].T @ R @ control_inputs[:,k])
    state_error_N = get_state_error(N)
    cost += state_error_N.T @ S @ state_error_N
    # g, glb and gub are not changed in this case
    # ------------------------------------------------------------------------------
    # Here ends the part for your individual extension to the MPC problem definition
    # ------------------------------------------------------------------------------


    # writing back to the dictionary, because after reassigning (e.g. with 'g = casadi.vertcat(g, ...)') the entry constraints['g'] does not get updated
    cost_and_constraints['cost'] = cost
    cost_and_constraints['g'] = g
    cost_and_constraints['glb'] = glb
    cost_and_constraints['gub'] = gub
  except Exception as e:
    print(f"Error while adding the mpc_component '{component_name}'. original exception: {e}")
    raise e