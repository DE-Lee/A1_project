#!/usr/bin/env python3
"""
Twist Command Stabilizer
Filters and stabilizes cmd_vel commands from upper-level planners (Nav2/ML models)
Ensures commands are executable by hardware and prevents oscillations
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from collections import deque


class ExponentialFilter:
    """Exponential moving average filter"""

    def __init__(self, alpha=0.3):
        self.alpha = alpha
        self.value = None

    def update(self, new_value):
        """Update filter with new value"""
        if self.value is None:
            self.value = new_value
        else:
            self.value = self.alpha * new_value + (1 - self.alpha) * self.value
        return self.value

    def reset(self):
        """Reset filter"""
        self.value = None


class MovingAverageFilter:
    """Simple moving average filter"""

    def __init__(self, window_size=5):
        self.window_size = window_size
        self.buffer = deque(maxlen=window_size)

    def update(self, value):
        """Add value and return filtered result"""
        self.buffer.append(value)
        return sum(self.buffer) / len(self.buffer)

    def reset(self):
        """Clear buffer"""
        self.buffer.clear()


class MedianFilter:
    """Median filter to remove outliers"""

    def __init__(self, window_size=5):
        self.window_size = window_size
        self.buffer = deque(maxlen=window_size)

    def update(self, value):
        """Add value and return median"""
        self.buffer.append(value)
        return float(np.median(list(self.buffer)))

    def reset(self):
        """Clear buffer"""
        self.buffer.clear()


class TwistStabilizer(Node):
    """
    Stabilizes twist commands using multiple filtering strategies
    Combines median filter (outlier rejection) + exponential smoothing
    """

    def __init__(self):
        super().__init__('twist_stabilizer')

        # Declare parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('rate_hz', 50.0),
                ('filter_window_size', 5),
                ('exponential_alpha', 0.3),
                ('max_linear_velocity', 1.5),
                ('max_angular_velocity', 2.0),
                ('jerk_limit_linear', 5.0),
                ('jerk_limit_angular', 10.0),
                ('velocity_tolerance', 0.02),
                ('zero_velocity_threshold', 0.01),
                ('command_timeout', 0.5),
                ('enable_median_filter', True),
                ('enable_exponential_filter', True),
                ('enable_jerk_limit', True),
            ]
        )

        # Get parameters
        self.rate_hz = self.get_parameter('rate_hz').value
        self.filter_window = self.get_parameter('filter_window_size').value
        self.exp_alpha = self.get_parameter('exponential_alpha').value
        self.max_linear_vel = self.get_parameter('max_linear_velocity').value
        self.max_angular_vel = self.get_parameter('max_angular_velocity').value
        self.jerk_limit_linear = self.get_parameter('jerk_limit_linear').value
        self.jerk_limit_angular = self.get_parameter('jerk_limit_angular').value
        self.velocity_tolerance = self.get_parameter('velocity_tolerance').value
        self.zero_vel_threshold = self.get_parameter('zero_velocity_threshold').value
        self.command_timeout = self.get_parameter('command_timeout').value
        self.enable_median = self.get_parameter('enable_median_filter').value
        self.enable_exp = self.get_parameter('enable_exponential_filter').value
        self.enable_jerk = self.get_parameter('enable_jerk_limit').value

        # Initialize filters
        self.linear_median = MedianFilter(self.filter_window)
        self.angular_median = MedianFilter(self.filter_window)
        self.linear_exp = ExponentialFilter(self.exp_alpha)
        self.angular_exp = ExponentialFilter(self.exp_alpha)

        # State tracking
        self.last_output_linear = 0.0
        self.last_output_angular = 0.0
        self.last_accel_linear = 0.0
        self.last_accel_angular = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.raw_cmd_linear = 0.0
        self.raw_cmd_angular = 0.0

        # Publishers and subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist, 'cmd_vel_unstable', self.cmd_vel_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, 'odom', self.odom_callback, 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel_raw', 10)

        # Processing timer
        self.dt = 1.0 / self.rate_hz
        self.timer = self.create_timer(self.dt, self.process_loop)

        self.get_logger().info('Twist Stabilizer initialized')
        self.get_logger().info(f'Filters: median={self.enable_median}, exponential={self.enable_exp}, jerk_limit={self.enable_jerk}')
        self.get_logger().info(f'Max velocities: linear={self.max_linear_vel}, angular={self.max_angular_vel}')
        self.get_logger().info(f'Jerk limits: linear={self.jerk_limit_linear}, angular={self.jerk_limit_angular}')

    def cmd_vel_callback(self, msg):
        """Receive raw command velocity"""
        self.raw_cmd_linear = msg.linear.x
        self.raw_cmd_angular = msg.angular.z
        self.last_cmd_time = self.get_clock().now()

    def odom_callback(self, msg):
        """Odometry callback - can be used for feedback if needed"""
        pass

    def apply_jerk_limit(self, current_vel, target_vel, last_accel, jerk_limit, dt):
        """
        Limit jerk (rate of acceleration change)

        Args:
            current_vel: Current velocity
            target_vel: Target velocity
            last_accel: Previous acceleration
            jerk_limit: Maximum jerk
            dt: Time step

        Returns:
            (limited_velocity, new_acceleration)
        """
        # Calculate desired acceleration
        desired_accel = (target_vel - current_vel) / dt

        # Limit change in acceleration (jerk)
        max_accel_change = jerk_limit * dt
        accel_diff = desired_accel - last_accel
        accel_diff = np.clip(accel_diff, -max_accel_change, max_accel_change)

        new_accel = last_accel + accel_diff
        limited_vel = current_vel + new_accel * dt

        return limited_vel, new_accel

    def process_loop(self):
        """Main processing loop"""
        current_time = self.get_clock().now()
        time_since_cmd = (current_time - self.last_cmd_time).nanoseconds / 1e9

        # Check timeout
        if time_since_cmd > self.command_timeout:
            self.raw_cmd_linear = 0.0
            self.raw_cmd_angular = 0.0

        # Start with raw commands
        processed_linear = self.raw_cmd_linear
        processed_angular = self.raw_cmd_angular

        # Apply velocity limits
        processed_linear = np.clip(processed_linear, -self.max_linear_vel, self.max_linear_vel)
        processed_angular = np.clip(processed_angular, -self.max_angular_vel, self.max_angular_vel)

        # Apply median filter (remove outliers)
        if self.enable_median:
            processed_linear = self.linear_median.update(processed_linear)
            processed_angular = self.angular_median.update(processed_angular)

        # Apply exponential smoothing
        if self.enable_exp:
            processed_linear = self.linear_exp.update(processed_linear)
            processed_angular = self.angular_exp.update(processed_angular)

        # Apply jerk limiting
        if self.enable_jerk:
            processed_linear, self.last_accel_linear = self.apply_jerk_limit(
                self.last_output_linear, processed_linear,
                self.last_accel_linear, self.jerk_limit_linear, self.dt
            )
            processed_angular, self.last_accel_angular = self.apply_jerk_limit(
                self.last_output_angular, processed_angular,
                self.last_accel_angular, self.jerk_limit_angular, self.dt
            )

        # Apply zero threshold
        if abs(processed_linear) < self.zero_vel_threshold:
            processed_linear = 0.0
        if abs(processed_angular) < self.zero_vel_threshold:
            processed_angular = 0.0

        # Update state
        self.last_output_linear = processed_linear
        self.last_output_angular = processed_angular

        # Publish stabilized command
        cmd = Twist()
        cmd.linear.x = float(processed_linear)
        cmd.angular.z = float(processed_angular)
        self.cmd_vel_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TwistStabilizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
