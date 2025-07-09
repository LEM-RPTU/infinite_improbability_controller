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
  components_params_info.default[component_name+".w_radius"]     = 500.0
  components_params_info.description[component_name+".w_radius"] = "weight on ( 1 / turning_radius ) ^ 2"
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
    if(kinematic_info.name == "differential"):
      def one_devided_by_squared_radius(k):
        linear_velocity = states[kinematic_info.state_index["linear_velocity"],k]
        angular_velocity = states[kinematic_info.state_index["angular_velocity"],k]
        # ang_vel = lin_vel / radius
        # 1/radius = ang_vel / lin_vel
        # hence introduce a panelty on 1/(radius+epsilon) 
        # with epsilon > 0 to not devide by 0
        return (angular_velocity**2) / (linear_velocity**2 +1e-3)
    elif(kinematic_info.name == "ackermann"):
      def one_devided_by_squared_radius(k):
        axis_distance = kinematic_params_as_dict["axis_distance"]
        steering_angle = states[kinematic_info.state_index["steering_angle"],k]
        # radius = axis_distance / tan( steering_angle )
        return ( casadi.tan(steering_angle) / axis_distance )**2
    else:
      raise ValueError(f"Error: The mpc_component 'cost_on_small_turning_radius' is currently only compatible with the kinematic_type 'differential' and 'ackermann', but you chose '{kinematic_info.name}'")
    w_radius = get_param(component_name+".w_radius")
    # Punishment for small turning radius
    for k in range(1, N+1): # k = 1 ... N
      cost += w_radius * one_devided_by_squared_radius(k)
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