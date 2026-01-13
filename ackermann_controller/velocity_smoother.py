#!/usr/bin/env python3
"""
Velocity Smoother Node with PID Control
Smooths cmd_vel commands to prevent sudden acceleration/deceleration
Uses PID to ensure smooth velocity transitions within robot's physical limits
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from collections import deque


class PIDController:
    """Simple PID controller for velocity smoothing"""

    def __init__(self, kp, ki, kd, output_limits=(-1.0, 1.0)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limits = output_limits

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None

    def compute(self, setpoint, measurement, current_time):
        """
        Compute PID output

        Args:
            setpoint: Target value
            measurement: Current measured value
            current_time: Current timestamp in seconds

        Returns:
            Control output
        """
        error = setpoint - measurement

        if self.prev_time is None:
            dt = 0.02  # Default 50Hz
        else:
            dt = current_time - self.prev_time
            dt = max(dt, 0.001)  # Prevent division by zero

        # Proportional term
        p_term = self.kp * error

        # Integral term with anti-windup
        self.integral += error * dt
        # Clamp integral to prevent windup
        max_integral = abs(self.output_limits[1] - self.output_limits[0]) / (2.0 * self.ki) if self.ki > 0 else 1.0
        self.integral = np.clip(self.integral, -max_integral, max_integral)
        i_term = self.ki * self.integral

        # Derivative term
        if dt > 0:
            derivative = (error - self.prev_error) / dt
        else:
            derivative = 0.0
        d_term = self.kd * derivative

        # Compute output
        output = p_term + i_term + d_term
        output = np.clip(output, self.output_limits[0], self.output_limits[1])

        # Update state
        self.prev_error = error
        self.prev_time = current_time

        return output

    def reset(self):
        """Reset PID state"""
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None


class VelocitySmoother(Node):
    """
    Velocity smoother node that applies PID control to smooth cmd_vel commands
    Prevents sudden acceleration/deceleration based on robot's physical constraints
    """

    def __init__(self):
        super().__init__('velocity_smoother')

        # Declare parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('rate_hz', 50.0),
                ('max_linear_velocity', 1.5),
                ('max_angular_velocity', 2.0),
                ('max_linear_acceleration', 1.0),
                ('max_linear_deceleration', 1.5),
                ('max_angular_acceleration', 2.5),
                ('max_angular_deceleration', 3.0),
                ('linear_pid_kp', 1.2),
                ('linear_pid_ki', 0.05),
                ('linear_pid_kd', 0.15),
                ('angular_pid_kp', 1.5),
                ('angular_pid_ki', 0.03),
                ('angular_pid_kd', 0.2),
                ('velocity_timeout', 0.5),
                ('deadband_linear', 0.01),
                ('deadband_angular', 0.01),
            ]
        )

        # Get parameters
        self.rate_hz = self.get_parameter('rate_hz').value
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        self.max_linear_accel = self.get_parameter('max_linear_acceleration').value
        self.max_linear_decel = self.get_parameter('max_linear_deceleration').value
        self.max_angular_accel = self.get_parameter('max_angular_acceleration').value
        self.max_angular_decel = self.get_parameter('max_angular_deceleration').value
        self.velocity_timeout = self.get_parameter('velocity_timeout').value
        self.deadband_linear = self.get_parameter('deadband_linear').value
        self.deadband_angular = self.get_parameter('deadband_angular').value

        # Initialize PID controllers
        linear_kp = self.get_parameter('linear_pid_kp').value
        linear_ki = self.get_parameter('linear_pid_ki').value
        linear_kd = self.get_parameter('linear_pid_kd').value
        angular_kp = self.get_parameter('angular_pid_kp').value
        angular_ki = self.get_parameter('angular_pid_ki').value
        angular_kd = self.get_parameter('angular_pid_kd').value

        self.linear_pid = PIDController(
            linear_kp, linear_ki, linear_kd,
            output_limits=(-self.max_linear_vel, self.max_linear_vel)
        )
        self.angular_pid = PIDController(
            angular_kp, angular_ki, angular_kd,
            output_limits=(-self.max_angular_vel, self.max_angular_vel)
        )

        # State variables
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.last_cmd_time = self.get_clock().now()

        # Publishers and subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_vel_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # Control timer
        self.dt = 1.0 / self.rate_hz
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info('Velocity Smoother initialized')
        self.get_logger().info(f'Max velocities: linear={self.max_linear_vel}, angular={self.max_angular_vel}')
        self.get_logger().info(f'Max accelerations: linear={self.max_linear_accel}, angular={self.max_angular_accel}')
        self.get_logger().info(f'PID gains: Linear(P={linear_kp}, I={linear_ki}, D={linear_kd}), Angular(P={angular_kp}, I={angular_ki}, D={angular_kd})')

    def cmd_vel_callback(self, msg):
        """Receive target velocity commands"""
        self.target_linear = np.clip(msg.linear.x, -self.max_linear_vel, self.max_linear_vel)
        self.target_angular = np.clip(msg.angular.z, -self.max_angular_vel, self.max_angular_vel)
        self.last_cmd_time = self.get_clock().now()

    def odom_callback(self, msg):
        """Update current velocity from odometry"""
        self.current_linear = msg.twist.twist.linear.x
        self.current_angular = msg.twist.twist.angular.z

    def apply_acceleration_limits(self, current, target, max_accel, max_decel, dt):
        """
        Apply acceleration/deceleration limits to velocity change

        Args:
            current: Current velocity
            target: Target velocity
            max_accel: Maximum acceleration
            max_decel: Maximum deceleration
            dt: Time step

        Returns:
            Limited velocity
        """
        velocity_diff = target - current

        if velocity_diff > 0:
            # Accelerating
            max_change = max_accel * dt
        else:
            # Decelerating
            max_change = max_decel * dt

        limited_diff = np.clip(velocity_diff, -max_change, max_change)
        return current + limited_diff

    def control_loop(self):
        """Main control loop - runs at fixed rate"""
        current_time = self.get_clock().now()
        time_since_cmd = (current_time - self.last_cmd_time).nanoseconds / 1e9

        # Check for command timeout
        if time_since_cmd > self.velocity_timeout:
            self.target_linear = 0.0
            self.target_angular = 0.0

        # Apply acceleration limits
        limited_linear = self.apply_acceleration_limits(
            self.current_linear, self.target_linear,
            self.max_linear_accel, self.max_linear_decel, self.dt
        )
        limited_angular = self.apply_acceleration_limits(
            self.current_angular, self.target_angular,
            self.max_angular_accel, self.max_angular_decel, self.dt
        )

        # Apply PID control for smooth tracking
        timestamp = current_time.nanoseconds / 1e9
        output_linear = self.linear_pid.compute(limited_linear, self.current_linear, timestamp)
        output_angular = self.angular_pid.compute(limited_angular, self.current_angular, timestamp)

        # Apply deadband
        if abs(output_linear) < self.deadband_linear:
            output_linear = 0.0
        if abs(output_angular) < self.deadband_angular:
            output_angular = 0.0

        # Publish smoothed command
        cmd = Twist()
        cmd.linear.x = float(output_linear)
        cmd.angular.z = float(output_angular)
        self.cmd_vel_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = VelocitySmoother()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
