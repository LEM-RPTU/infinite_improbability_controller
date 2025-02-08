#!/usr/bin/env python3

import casadi as casadi
import matplotlib.pyplot as plot
from kinematics import differential


def main():
    initial_state = [0.0, 0.0, 0.0, 0.0, 0.0]
    parameters = []
    input = [1.0, 0.0]
    simulation_time = 10.0
    use_rk4 = True
    sample_time = 0.1
    discrete_ssm, kinematic_info = differential.differential_drive_model(use_rk4, sample_time)
    kinematic_info.print()
    
    time = 0.0
    state = initial_state
    states = []
    times = []
    inputs = []
    while time <= simulation_time:
        state = discrete_ssm(state, input, parameters)
        states.append(state)
        times.append(time)
        inputs.append(input)
        time += sample_time
        
    x = []
    y = []
    heading_angle = []
    linear_velocity = []
    linear_accelerations = []
    steering_angle = []
    for state in states:
        x.append(state[0].full()[0,0])
        y.append(state[1].full()[0,0])
        heading_angle.append(state[2].full()[0,0])
        linear_velocity.append(state[3].full()[0,0])
    for input in inputs:
        linear_accelerations.append(input[0])
        steering_angle.append(input[1])

    # Create the plot for each set of y-values
    plot.figure(figsize=(10, 6))
    
    # Plot each variable with different styles or colors
    plot.plot(times, x, label='State: X Position')
    plot.plot(times, y, label='State: Y Position')
    plot.plot(times, heading_angle, label='State: Heading Angle')
    plot.plot(times, linear_velocity, label='State: Linear Velocity')
    plot.plot(times, linear_accelerations, label='Input: Linear Acceleration')
    plot.plot(times, steering_angle, label='Input: Steering Angle')

    plot.xlabel('Time (s)')
    plot.ylabel('Value')
    plot.title('State Variables Over Time')
    plot.legend()
    plot.grid(True)
    
    plot.show()
    
if __name__ == "__main__":
    main()