#!/usr/bin/env python3

import rclpy
import math
import os
import yaml
import csv
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from nav2_msgs.action import NavigateThroughPoses
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Path
from builtin_interfaces.msg import Time
from functools import partial
from ament_index_python.packages import get_package_share_directory
import rclpy.time
import copy

class VelSmootherIntegrator(Node):

    def __init__(self):
        super().__init__('vel_smoother_integrator')

        # Parameters
        self.declare_parameter('params_file', 'default_string')
        this_mpc_package_share = get_package_share_directory('nav2_iic_velocity_smoother')
        default_params_file_path = os.path.join(this_mpc_package_share, 'config', 'default_params.yaml')
        self.params_file_path = self.get_parameter('params_file').get_parameter_value().string_value
        with open(self.params_file_path, 'r') as stream:
            self.params_file = yaml.safe_load(stream)
        self.mpc_cycle_time = 1.0 / float(self.params_file.get('controller_server').get('ros__parameters').get('controller_frequency'))
        self.mpc_cycle_time_duration = rclpy.duration.Duration(seconds=self.mpc_cycle_time)

        self.timer_ = self.create_timer(2e-3, self.smoother_cycle)
        self.sub_ = self.create_subscription(Twist, 'cmd_vel_nav', self.update, 10) # is 10 right? I quess the counterpart has to match this, right?
        self.pub_ = self.create_publisher(Twist, 'cmd_vel', 10) # is 10 right? I quess the counterpart has to match this, right?

        # Each new command starts a ramp with constant acceleration from last_vel (at last_vel_time) to next_vel (at next_vel_time).
        self.last_vel = Twist()
        self.last_vel_time = self.get_clock().now()
        self.next_vel = Twist()
        self.next_vel_time = self.get_clock().now()
        self.acceleration = Twist()
        # Only publish while the controller is driving. When the robot has been commanded to stand still,
        # stay quiet, so that other nodes can use cmd_vel (e.g. the spin and backup recoveries of behavior_server).
        self.is_publishing = False

    def update(self, msg:Twist):
        now = self.get_clock().now()
        # Start the new ramp from the velocity that is sent right now, so that cmd_vel has no jump,
        # even if this command arrives earlier or later than one cycle after the previous one.
        self.last_vel = self.velocity_at(now)
        self.last_vel_time = now
        self.next_vel = msg
        self.next_vel_time = now + self.mpc_cycle_time_duration # here I receive the velocity at k=1 (not k=0), which therefore corresponds to a time point, that is 1 step in the future
        self.acceleration.linear.x = (self.next_vel.linear.x - self.last_vel.linear.x) / self.mpc_cycle_time
        self.acceleration.linear.y = (self.next_vel.linear.y - self.last_vel.linear.y) / self.mpc_cycle_time
        self.acceleration.linear.z = (self.next_vel.linear.z - self.last_vel.linear.z) / self.mpc_cycle_time
        self.acceleration.angular.x = (self.next_vel.angular.x - self.last_vel.angular.x) / self.mpc_cycle_time
        self.acceleration.angular.y = (self.next_vel.angular.y - self.last_vel.angular.y) / self.mpc_cycle_time
        self.acceleration.angular.z = (self.next_vel.angular.z - self.last_vel.angular.z) / self.mpc_cycle_time
        self.is_publishing = True

    def velocity_at(self, time):
        """Velocity on the current ramp. Before the ramp starts it is last_vel, after it ends it stays next_vel."""
        delta_t = (time - self.last_vel_time).nanoseconds * 1e-9
        delta_t = min(max(delta_t, 0.0), self.mpc_cycle_time)
        integrated_vel = Twist()
        integrated_vel.linear.x = self.last_vel.linear.x + delta_t * self.acceleration.linear.x
        integrated_vel.linear.y = self.last_vel.linear.y + delta_t * self.acceleration.linear.y
        integrated_vel.linear.z = self.last_vel.linear.z + delta_t * self.acceleration.linear.z
        integrated_vel.angular.x = self.last_vel.angular.x + delta_t * self.acceleration.angular.x
        integrated_vel.angular.y = self.last_vel.angular.y + delta_t * self.acceleration.angular.y
        integrated_vel.angular.z = self.last_vel.angular.z + delta_t * self.acceleration.angular.z
        return integrated_vel

    def smoother_cycle(self):
        if(self.is_publishing):
            now = self.get_clock().now()
            self.pub_.publish(self.velocity_at(now))
            ramp_is_finished = now >= self.next_vel_time
            if(ramp_is_finished and self.next_vel == Twist()):
                self.is_publishing = False


def main(args=None):
    rclpy.init(args=args)
    vel_smoother_integrator = VelSmootherIntegrator()
    try:
        rclpy.spin(vel_smoother_integrator)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C or shutdown by ros2 launch
    vel_smoother_integrator.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
