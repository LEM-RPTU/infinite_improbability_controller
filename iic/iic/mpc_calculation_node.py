#!/usr/bin/env python3

import rclpy
import yaml
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PointStamped, Twist, TwistStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from tf2_ros.transform_listener import TransformListener
from tf2_ros.buffer import Buffer
from tf2_ros import TransformException
from tf2_geometry_msgs import do_transform_point, do_transform_pose, do_transform_vector3
from nav2_iic_interfaces.srv import MpcCalculation, GiveWaypointsToMpc
from builtin_interfaces.msg import Time
from nav2_dynamic_interface.msg import ObstacleSequenceArray
from functools import partial
from ament_index_python.packages import get_package_share_directory
import rclpy.time
import numpy as np
import math
from casadi import *
from casadi.tools import *
from iic.define_mpc import create_mpc_problem
from iic.parameter_reader import ParameterReader
from ament_index_python.packages import get_package_share_directory

from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

def stamp_2_float(stamp):
    return stamp.sec * 1.0 + stamp.nanosec * 1e-9

class MpcCalculationNode(Node):

    def __init__(self):
        super().__init__('mpc_calculation_node')

        # parameter
        self.declare_parameter('params_file', 'no_file')
        self.params_file_path = self.get_parameter('params_file').get_parameter_value().string_value
        this_mpc_package_share = get_package_share_directory('iic')
        nav2_pkg_share = get_package_share_directory('nav2_dynamic')
        default_params_file_path = os.path.join(this_mpc_package_share, 'config', 'default_params.yaml')
        navigation_params_file_path = os.path.join(nav2_pkg_share, 'config/navigation', 'nav2_params_plugin.yaml')

        #param_reader = ParameterReader(self.params_file_path, default_params_file_path, self.get_logger())
        param_reader = ParameterReader(navigation_params_file_path, default_params_file_path, self.get_logger()) # use when starting in terminal
        self.mpc_cycle_time = 1.0 / param_reader.get_controller_frequency()
        self.N = param_reader.get_param('length_prediction_horizon')
        self.max_number_dym_obstacles = param_reader.get_param('number_dym_obstacles')
        self.w_k_at_waypoints = param_reader.get_param('w_k_at_waypoints')
        self.scaling_ellipse_ref = param_reader.get_param('scaling_ellipse_ref')
        self.d_min = param_reader.get_param('d_min')
        self.desired_velocity = param_reader.get_param('desired_velocity')
        self.consider_static_obstacles = param_reader.get_param('consider_static_obstacles')
        self.number_static_obst = param_reader.get_param('number_static_obst')
        self.compensate_computation_time = param_reader.get_param('compensate_computation_time')
        self.expected_computation_time = param_reader.get_param('expected_computation_time')
        self.desired_distance = self.desired_velocity * self.mpc_cycle_time

        # define MPC problem
        self.mpc_problem = create_mpc_problem(param_reader)

        qos_profile_scan = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10
        )

        # subscriber and publisher
        self.mpc_calculation_srv = self.create_service(MpcCalculation, 'mpc_calculation', self.mpc_cycle)
        self.receive_waypoints_srv = self.create_service(GiveWaypointsToMpc, 'give_waypoints_to_mpc', self.store_waypoints)
        self.local_path_pub = self.create_publisher(Path, 'local_plan', 10)
        self.dym_obstacle_sub = self.create_subscription(ObstacleSequenceArray, 'obstacles_sequences', self.store_dyn_obstacles, 1)
        self.lidar_sub = self.create_subscription(LaserScan, 'scan', self.store_lidar, qos_profile_scan)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.init_vel = np.array([[0], [0]])
        self.vel_at_start_of_cycle = np.array([[0], [0]])
        self.acc_at_start_of_cycle = np.array([[0], [0]])
        self.states_ig = np.array([[0 for step in range(self.N + 1)] for n_state_entry in range(5)])
        self.control_inputs_ig = np.array([[0 for step in range(self.N)] for n_input_entry in range(2)])
        self.cycle_num = 0
        self.latest_dyn_obstacles = None
        self.waypoints = None
        self.latest_lidar = None
        self.latest_dyn_obstacles_cycle = None
        self.number_dym_obstacles_cycle = None
        self.dummy_obstacle_distance = 100.0 # [m] distance of dummy obstacles 


    def mpc_cycle(self, request, response):
        self.get_logger().info('MPC_CYCLE!')

        # save latest_dyn_obstacles at start of mpc_cycle for consistency during one cycle.
        
        self.latest_dyn_obstacles_cycle = self.latest_dyn_obstacles

        # don't start before the first predictions of dynamic obstacles arrived (the predictor also publishes, if no obstacles are perceived)
        if((self.latest_dyn_obstacles_cycle is None) or ((self.latest_lidar is None) and self.consider_static_obstacles)):
            self.get_logger().info('abord cycle')
            response.cmd_vel = TwistStamped() # has zero velocity by default 
            return response

        # convert request data to np.array
        ref_path_list = []
        for pose_stamped in request.reference_path.poses:
            p = pose_stamped.pose.position
            ref_path_list.append([p.x, p.y])
        ref_path_np = np.array(ref_path_list).T

        qz = request.current_pose.orientation.z
        qw = request.current_pose.orientation.w
        heading_angle = np.sign(qz)*2.0*np.arccos(qw) # for rotation around z-axis
        current_pose_np = np.array([[request.current_pose.position.x], [request.current_pose.position.y], [heading_angle]])
        dyn_obst_as_np_array = self.get_interpolated_dyn_obstacles(current_pose_np)
        do_positions, do_rotation_matrices, do_eig_values = self.get_rotationmatrix_and_eigenvalues(dyn_obst_as_np_array)

        # generate w_k to increase weight on position at the waypoints
        w_k = np.ones(self.N + 1)
        chosen_indices = []
        start_search = 0
        if(self.waypoints is None):
            self.get_logger().error("MPC hasn't received the waypoints yet. Do you use <PublishGoalsViaServiceRequest goals=\"{goals}\"/> inside the behavior tree?")
        else:
            for wp in self.waypoints.poses:
                index_closest = 0
                smallest_dist = 1e9
                for k in range(start_search, self.N+1):
                    dist = distance_between_pose_stamped(wp, request.reference_path.poses[k])
                    if(dist < smallest_dist):
                        index_closest = k
                        smallest_dist = dist
                if(smallest_dist > self.desired_distance):
                    # some waypoints are far in the future, but the reference_path only goes up to k=N. So for some waypoints, there is no corresponding
                    # entry in the reference_path yet. The global plan goes exactly through all waypoints and the entries in reference_path is a subset of the entries
                    # in global plan and are selected, so that they are no significantly more than desired_distance apart from each other. A waypoint should not be
                    # significantly more than desired_distance/2.0 away from its corresponding entry in reference_path, if there is a corresponding entry.
                    break
                w_k[index_closest] = self.w_k_at_waypoints
                chosen_indices.append(index_closest)
                start_search = index_closest
            if(self.a_waypoint_is_in_a_forecast_region(do_positions, do_rotation_matrices, do_eig_values, chosen_indices, request.reference_path.poses)):
                w_k = np.ones(self.N + 1) # do not increase the weight on a waypoint, if it is not possible to achieve it because of a forecast region. Otherwise it could lead to a preventable violation of those, because they are also only implemented as soft constraints.
        self.get_logger().info('chosen time steps to get higher weights are: '+str(chosen_indices))

        # convert lidar signal to position of static obstacles (so)
        if(self.consider_static_obstacles):
            static_obst = []
            static_obst_path = Path() # TODO: only for testing. Remove this later again
            static_obst_path.header.frame_id = 'map'
            try:
                tf_map_to_lidar = self.tf_buffer.lookup_transform('map', self.latest_lidar.header.frame_id, rclpy.time.Time.from_msg(self.latest_lidar.header.stamp))
            except TransformException as ex:
                self.get_logger().warn(f'Could not transform from source_frame {self.latest_lidar.header.frame_id} to target_frame map: {ex}')
                try:
                    tf_map_to_lidar = self.tf_buffer.lookup_transform('map', self.latest_lidar.header.frame_id, rclpy.time.Time())
                except TransformException as ex:
                    self.get_logger().error(f'Could not transform from source_frame {self.latest_lidar.header.frame_id} to target_frame map: {ex}')
                    response.cmd_vel = TwistStamped() # has zero velocity by default 
                    return response
            for number_so in range(self.number_static_obst):
                angle = self.latest_lidar.angle_min + self.latest_lidar.angle_increment * number_so
                so_in_lidar_frame = PointStamped()
                so_in_lidar_frame.header = self.latest_lidar.header
                dist = self.latest_lidar.ranges[number_so]
                if(not math.isfinite(dist)):
                    dist = 1e6
                so_in_lidar_frame.point.x = dist * math.cos(angle)
                so_in_lidar_frame.point.y = dist * math.sin(angle)
                so_in_lidar_frame.point.z = 0.0
                so_in_map_frame = do_transform_point(so_in_lidar_frame, tf_map_to_lidar)
                so = [so_in_map_frame.point.x, so_in_map_frame.point.y]
                static_obst.append(so)
                test_ps = PoseStamped() # TODO: only for testing. Remove this later again
                test_ps.header.frame_id = 'map'
                test_ps.pose.position.x = so[0]
                test_ps.pose.position.y = so[1]
                static_obst_path.poses.append(test_ps)
            static_obst_np = np.array(static_obst).T
        else:
            static_obst_np = np.ones((2, self.number_static_obst)) * 1e6

        # compensate computation time
        if(self.compensate_computation_time):
            current_state = np.concatenate((current_pose_np, self.vel_at_start_of_cycle), axis=0)
            init_state = self.discrete_state_space_model(current_state, self.acc_at_start_of_cycle, self.expected_computation_time)
        else:
            init_state = np.concatenate((current_pose_np, self.init_vel), axis=0)

        # solve MPC problem
        opt_control_inputs, opt_states, opt_scaling_ellipse, opt_soft_constraint_tol_so, self.states_ig, self.control_inputs_ig = self.mpc_problem(init_state, ref_path_np, self.states_ig, self.control_inputs_ig, do_positions, do_rotation_matrices, do_eig_values, w_k, static_obst_np)
        opt_states_np = np.array(opt_states.full()) # .__float__() would work for scalar casadi.casadi.DM or for entries in such

        # combine output
        # you would expect to return opt_control_inputs[:,0], but because of how my own velocity smoother works, I need to send it the desired velocity at k=1
        response.cmd_vel.header.stamp = self.get_clock().now().to_msg()
        response.cmd_vel.twist.linear.x = opt_states_np[3, 1]
        response.cmd_vel.twist.angular.z = opt_states_np[4, 1]

        # create local_plan as Path (for visualization and recording)
        local_plan = Path()
        local_plan.header.frame_id = 'map'
        local_plan.header.stamp = self.get_clock().now().to_msg()
        for col in range(self.N + 1):
            pose_stamped = PoseStamped()
            pose_stamped.header.frame_id = local_plan.header.frame_id
            pose_stamped.header.stamp = local_plan.header.stamp
            pose_stamped.pose.position.x = opt_states_np[0, col]
            pose_stamped.pose.position.y = opt_states_np[1, col]
            heading_angle = opt_states_np[2, col]
            pose_stamped.pose.orientation.w = np.cos(heading_angle/2.0)
            pose_stamped.pose.orientation.w = np.sin(heading_angle/2.0)
            local_plan.poses.append(pose_stamped)
        self.local_path_pub.publish(local_plan)

        # outputs for debugging
        #self.get_logger().info('cycle_num:'+str(self.cycle_num))
        #self.get_logger().info('init_state:\n'+str(init_state))
        #self.get_logger().info('reference positions:\n'+str(ref_path_np))
        #self.get_logger().info('positions:\n'+str(opt_states_np[0:2,:]))
        #self.get_logger().info('heading:\n'+str(opt_states_np[2,:]*180.0/np.pi))
        #self.get_logger().info('linear  vel:\n'+str(opt_states_np[3,:]))
        #self.get_logger().info('angular vel:\n'+str(opt_states_np[4,:]))
        #self.get_logger().info('linear  acc:\n'+str(opt_control_inputs[0,:]))
        #self.get_logger().info('angular acc:\n'+str(opt_control_inputs[1,:]))

        # prepare for next cycle
        self.init_vel = opt_states_np[3:5, [1]] # assuming the desired velocity for k=1 is reached at the beginning of the next cycle
        self.vel_at_start_of_cycle = opt_states_np[3:5, [0]] + (self.mpc_cycle_time - self.expected_computation_time) * opt_control_inputs[:, [0]]
        self.acc_at_start_of_cycle = opt_control_inputs[:, [0]]
        self.cycle_num += 1

        # TODO: wait until at least the expected_computation_time has passed. (Best in C++ after measuring the actual computation time.)
        return response
    


    def store_dyn_obstacles(self, msg):
        if(len(msg.obstacle_sequences) == 0):
            self.latest_dyn_obstacles = msg # None or 0?

        elif(len(msg.obstacle_sequences[0].positions) <= 1): 
            one_of_the_pathes_is_empty = False
            for obst_num in range(len(msg.obstacle_sequences)):
                if(len(msg.obstacle_sequences[obst_num].positions) == 1): # if only the current pose has been sent:
                    msg.obstacle_sequences[obst_num].positions.append(msg.obstacle_sequences[obst_num].positions[0])
                    self.get_logger().info('received prediction with only 1 time step. This normally only happens at the beginning. The MPC will assume, that the obstacle won\'t move.')
                else:
                    self.get_logger().warn('received prediction with 0 time step. This should not happen.')
                    one_of_the_pathes_is_empty = True
            if(not one_of_the_pathes_is_empty):
                self.latest_dyn_obstacles = msg
            # If only the current position is send, it's better to fill up with the assumtion, that the robot won't move and already start moving.
            # This is done by appending the current position again. Then the pose for the first two time steps is the same and the extrapolation
            # in get_interpolated_dyn_obstacles(self) should lead to the assumption, that the obstacle stays at that position.
            # Otherways, both robots would wait for a few seconds and give no meaningful data for fitting a var-model to the other robots.
            # If then the robots start moving, the predictions are trash.
        else:
            self.latest_dyn_obstacles = msg
            #self.get_logger().info('received valid prediction')
    
    def store_waypoints(self, request, response):
        self.waypoints = request.waypoints
        self.get_logger().info('received '+str(len(self.waypoints.poses))+' waypoints')
        #self.get_logger().info('self.waypoints:\n'+str(self.waypoints))

        return response
    
    def store_lidar(self, msg):
        self.latest_lidar = msg
        if(len(msg.ranges) != self.number_static_obst):
            self.get_logger().error('Parameter number_static_obst: %s, doesn\'t match number of entries in the lidar message: %s' % (self.number_static_obst, len(msg.ranges)))

    
    def get_interpolated_dyn_obstacles(self, current_pose_np):
        #-> end up with an np array consisting of [x,y,cov0, cov1,cov6, cov7] timeseries, concatenated for all obstacles
          # [pose_with_cov_1.pose.position.x, pose_with_cov_1.pose.position.y, pose_with_cov_1.covariance[0],pose_with_cov_1.covariance[1],pose_with_cov_1.covariance[6],pose_with_cov_1.covariance[7]]
        #case: more dynamic obstacles than max possible for MPC structure -> fill up list with those closest to robot
        obstacle_sequences = list(self.latest_dyn_obstacles_cycle.obstacle_sequences)
        if(len(obstacle_sequences) > self.max_number_dym_obstacles):
            def dist_to_robot(obstacle_sequence):
                p = obstacle_sequence.positions[0].pose.position
                return math.hypot(p.x - current_pose_np[0, 0], p.y - current_pose_np[1, 0])
            self.get_logger().warn('%s dynamic obstacles perceived, but the MPC only has slots for %s. Only the closest ones are considered.' % (len(obstacle_sequences), self.max_number_dym_obstacles))
            # List of dynamic obstacles perceived, closest to current pose in ascending order, based on distance to robot, until max amount reached
            obstacle_sequences = sorted(obstacle_sequences, key=dist_to_robot)[:self.max_number_dym_obstacles]
        self.number_dym_obstacles_cycle = len(obstacle_sequences)   # amount of actual perceived obstacles
        self.get_logger().info('number_dym_obstacles_cycle: %s' %self.number_dym_obstacles_cycle)

        dyn_obst_as_list = []
        now = self.get_clock().now()
        clock_type = now.clock_type
        # time points of the prediction horizon matching the number of states
        mpc_time_points = [ (now + rclpy.duration.Duration(seconds=(k_mpc * self.mpc_cycle_time))) for k_mpc in range(self.N+1)] # time points of the prediction horizon matching the number of states
        prediction_step_size = rclpy.duration.Duration.from_msg(obstacle_sequences[0].delta_time).nanoseconds * 1e-9 if obstacle_sequences else 0.0
        number_prediction_steps = len(obstacle_sequences[0].positions) if obstacle_sequences else 0 # if there are obstacles
        # -> print number prediction_steps
        # wenn time of first prediction step unterschiedlich->?
        if obstacle_sequences:
            time_of_first_prediction_step = rclpy.time.Time.from_msg(obstacle_sequences[0].header.stamp, clock_type=clock_type)
            prediction_time_points = [ (time_of_first_prediction_step + rclpy.duration.Duration(seconds=(k_pred * prediction_step_size))) for k_pred in range(number_prediction_steps)]
        for dyn_obst_num in range(self.number_dym_obstacles_cycle):
            poses_with_cov = obstacle_sequences[dyn_obst_num].positions
            for k_mpc in range(self.N+1):
                t_desired = mpc_time_points[k_mpc] # -> should be the one closest to mpc???
                found_already = False
                for k_pred in range(1, number_prediction_steps): # go through steps of prediction to find the prediction step, that matches t_desired
                    if( (prediction_time_points[k_pred] > t_desired) & (not found_already) ):
                        dyn_obst_as_list.append((poses_with_cov[k_pred].pose.position.x, poses_with_cov[k_pred].pose.position.y, poses_with_cov[k_pred].covariance[0],poses_with_cov[k_pred].covariance[1],poses_with_cov[k_pred].covariance[6],poses_with_cov[k_pred].covariance[7]))
                        found_already = True
                if(not found_already): # Extrapolieren, wenn Länge der Praediktion zu kurz -> letzten Wert anhaengen
                    dyn_obst_as_list.append((poses_with_cov[-1].pose.position.x, poses_with_cov[-1].pose.position.y, poses_with_cov[-1].covariance[0],poses_with_cov[-1].covariance[1],poses_with_cov[-1].covariance[6],poses_with_cov[-1].covariance[7]))
                    self.get_logger().info('had to extrapolate the predictions of a dynamic obstacle to cover the whole prediction horizon of the MPC. Recommendation: make longer predictions of dynamic obstacles')

        #generate tiny dummy obstacle far away from robot & fill up the remaining list slots
        dummy_obstacle = (current_pose_np[0, 0] + self.dummy_obstacle_distance, current_pose_np[1, 0], 1e-6, 0.0, 0.0, 1e-6)
        for dyn_obst_num in range(self.number_dym_obstacles_cycle, self.max_number_dym_obstacles):
            for k_mpc in range(self.N+1):
                dyn_obst_as_list.append(dummy_obstacle)

        # outputs for debugging
        #self.get_logger().info('cycle_num:'+str(self.cycle_num))
        #self.get_logger().info('mpc_time_points:\n'+str(np.array([[stamp_2_float(time.to_msg())] for time in mpc_time_points])))
        #self.get_logger().info('prediction_time_points:\n'+str(np.array([[stamp_2_float(time.to_msg())] for time in prediction_time_points])))
        #self.get_logger().info('dyn_obst_as_np_array:\n'+str(np.array(dyn_obst_as_list).T))
        #self.get_logger().info('self.latest_dyn_obstacles:\n'+str(self.latest_dyn_obstacles))
        #self.get_logger().info('self.latest_dyn_obstacles_cycle:\n'+str(self.latest_dyn_obstacles_cycle))


        return np.array(dyn_obst_as_list, dtype=float).reshape(-1, 6).T # reshape keeps the shape (6, 0), if max_number_dym_obstacles is 0



    def get_rotationmatrix_and_eigenvalues(self, dyn_obst_as_np_array):
        number_columns = dyn_obst_as_np_array.shape[1]
        if(number_columns != ((self.N+1)*self.max_number_dym_obstacles)):
            self.get_logger().error('dimensions of dyn_obst_as_np_array are wrong')
        positions = np.empty((2, 0))
        rotation_matrices = np.empty((2, 0))
        eig_values = np.empty((2, 0))
        for col_mun in range(number_columns):
            col = dyn_obst_as_np_array[:,col_mun]
            positions = np.append(positions, col[0:2].reshape(2,1), axis=1)
            var = col[2:6].reshape(2,2)
            eig_val, R = np.linalg.eig(var)
            rotation_matrices = np.append(rotation_matrices, R, axis=1)
            eig_values = np.append(eig_values, eig_val.reshape(2,1), axis=1)
        return positions, rotation_matrices, eig_values
    


    def a_waypoint_is_in_a_forecast_region(self, do_positions, do_rotation_matrices, do_eig_values, chosen_indices, ref_poses):
        def coinsides(k_wp, dyn_obst_num):
            wp = ref_poses[k_wp]
            wp_as_np = np.array([[wp.pose.position.x], [wp.pose.position.y]])
            col_in_dyn_obst_as_np_array = dyn_obst_num * (self.N+1) + k_wp
            p = do_positions[:, [col_in_dyn_obst_as_np_array]]
            r = do_rotation_matrices[:, col_in_dyn_obst_as_np_array*2 : col_in_dyn_obst_as_np_array*2+2]
            ev = do_eig_values[:, col_in_dyn_obst_as_np_array]
            M1 = np.array([[ 1/(math.sqrt(ev[0])*self.scaling_ellipse_ref+self.d_min)**2,   0 ],
                           [ 0,   1/(math.sqrt(ev[1])*self.scaling_ellipse_ref+self.d_min)**2 ]])
            M0 = np.dot(np.dot(r, M1), r.T)
            v = wp_as_np - p
            return (np.dot(np.dot(v.T, M0), v) < 1.0) # compare to inequatity constraint
        one_of_them_coinside = False
        for k_wp in chosen_indices:
            for dyn_obst_num in range(self.number_dym_obstacles_cycle):
                if(coinsides(k_wp, dyn_obst_num)):
                    one_of_them_coinside = True
                    self.get_logger().info('waypoint at k='+str(k_wp)+' is inside the forecast region of obstacle '+str(dyn_obst_num)+' for this k and therefore the weight on the waypoints is not increased.')
        return one_of_them_coinside



    def discrete_state_space_model(self, state_k, control_input_k, delta_t):
        def continuous_ssm(state, input):
            state_dot = np.zeros((5, 1))
            state_dot[0,0] = cos(state[2,0])*state[3,0]
            state_dot[1,0] = sin(state[2,0])*state[3,0]
            state_dot[2,0] = state[4,0]
            state_dot[3,0] = input[0,0]
            state_dot[4,0] = input[1,0]
            return state_dot
        # RK4
        k1 = continuous_ssm(state_k                   , control_input_k)
        k2 = continuous_ssm(state_k + (delta_t/2) * k1, control_input_k)
        k3 = continuous_ssm(state_k + (delta_t/2) * k2, control_input_k)
        k4 = continuous_ssm(state_k +  delta_t    * k3, control_input_k)
        state_kp1 = state_k + (delta_t/6) * (k1 + 2*k2 + 2*k3 + k4)
        #self.get_logger().info('current state'+str(state_k))
        #self.get_logger().info('predicted state'+str(state_kp1))
        return state_kp1



def distance_between_pose_stamped(p1, p2):
    p1p = p1.pose.position
    p2p = p2.pose.position
    return sqrt( (p1p.x - p2p.x)**2 + (p1p.y - p2p.y)**2 )



def main(args=None):
    rclpy.init(args=args)
    mpc_calculation_node = MpcCalculationNode()
    rclpy.spin(mpc_calculation_node)
    mpc_calculation_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()