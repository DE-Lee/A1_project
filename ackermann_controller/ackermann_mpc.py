#!/usr/bin/env python3
"""
Model Predictive Control (MPC) for Ackermann Steering Robot
Implements path tracking with kinematic constraints and collision avoidance
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
import numpy as np
from collections import deque
import math


class AckermannKinematics:
    """Ackermann steering kinematic model"""

    def __init__(self, wheelbase, max_steer_angle):
        self.wheelbase = wheelbase
        self.max_steer_angle = max_steer_angle

    def predict_state(self, state, velocity, steering_angle, dt):
        """
        Predict next state using bicycle model

        Args:
            state: [x, y, theta]
            velocity: Linear velocity (m/s)
            steering_angle: Steering angle (rad)
            dt: Time step (s)

        Returns:
            Next state [x, y, theta]
        """
        x, y, theta = state
        steering_angle = np.clip(steering_angle, -self.max_steer_angle, self.max_steer_angle)

        # Bicycle model kinematics
        if abs(steering_angle) < 1e-6:
            # Straight line motion
            x_next = x + velocity * np.cos(theta) * dt
            y_next = y + velocity * np.sin(theta) * dt
            theta_next = theta
        else:
            # Curved motion
            turning_radius = self.wheelbase / np.tan(steering_angle)
            angular_velocity = velocity / turning_radius

            x_next = x + velocity * np.cos(theta) * dt
            y_next = y + velocity * np.sin(theta) * dt
            theta_next = theta + angular_velocity * dt

        return np.array([x_next, y_next, theta_next])

    def compute_steering_from_angular_vel(self, linear_vel, angular_vel):
        """
        Convert angular velocity to steering angle

        Args:
            linear_vel: Linear velocity (m/s)
            angular_vel: Angular velocity (rad/s)

        Returns:
            Steering angle (rad)
        """
        if abs(linear_vel) < 1e-3:
            return 0.0

        # From v_angular = v_linear / R and tan(delta) = L / R
        # We get: tan(delta) = L * v_angular / v_linear
        steering_angle = np.arctan2(self.wheelbase * angular_vel, linear_vel)
        return np.clip(steering_angle, -self.max_steer_angle, self.max_steer_angle)


class SimpleMPC:
    """
    Simplified Model Predictive Controller for path tracking
    Uses iterative optimization for control prediction
    """

    def __init__(self, kinematics, horizon=10, dt=0.1):
        self.kinematics = kinematics
        self.horizon = horizon
        self.dt = dt

        # Cost weights
        self.weight_position = 1.0
        self.weight_heading = 0.5
        self.weight_velocity = 0.1
        self.weight_control_change = 0.3

    def compute_control(self, current_state, target_path, current_vel, obstacles=None):
        """
        Compute optimal control using MPC

        Args:
            current_state: [x, y, theta]
            target_path: List of [x, y, theta] waypoints
            current_vel: Current linear velocity
            obstacles: Optional list of obstacle distances

        Returns:
            (linear_velocity, angular_velocity)
        """
        if len(target_path) == 0:
            return 0.0, 0.0

        # Find closest point on path
        closest_idx = self._find_closest_point(current_state[:2], target_path)

        # Extract target points for horizon
        target_points = []
        for i in range(self.horizon):
            idx = min(closest_idx + i, len(target_path) - 1)
            target_points.append(target_path[idx])

        # Simple gradient descent optimization
        best_cost = float('inf')
        best_vel = 0.0
        best_angular = 0.0

        # Sample control space
        vel_samples = np.linspace(0.0, 0.8, 5)
        angular_samples = np.linspace(-1.5, 1.5, 7)

        for v in vel_samples:
            for w in angular_samples:
                cost = self._evaluate_trajectory(
                    current_state, v, w, target_points, current_vel, obstacles
                )
                if cost < best_cost:
                    best_cost = cost
                    best_vel = v
                    best_angular = w

        return best_vel, best_angular

    def _evaluate_trajectory(self, state, velocity, angular_vel, target_points, current_vel, obstacles):
        """Evaluate cost of a trajectory"""
        total_cost = 0.0
        predicted_state = state.copy()

        steering_angle = self.kinematics.compute_steering_from_angular_vel(velocity, angular_vel)

        for i in range(min(self.horizon, len(target_points))):
            # Predict next state
            predicted_state = self.kinematics.predict_state(
                predicted_state, velocity, steering_angle, self.dt
            )

            # Position error
            target = target_points[i]
            pos_error = np.sqrt((predicted_state[0] - target[0])**2 + (predicted_state[1] - target[1])**2)
            total_cost += self.weight_position * pos_error

            # Heading error
            if len(target) > 2:
                heading_error = abs(self._normalize_angle(predicted_state[2] - target[2]))
                total_cost += self.weight_heading * heading_error

        # Control smoothness cost
        vel_change = abs(velocity - current_vel)
        total_cost += self.weight_control_change * vel_change

        # Obstacle avoidance cost
        if obstacles is not None:
            min_obstacle_dist = np.min(obstacles) if len(obstacles) > 0 else 10.0
            if min_obstacle_dist < 0.5:
                # High penalty for being too close to obstacles
                total_cost += 100.0 * (0.5 - min_obstacle_dist)

        return total_cost

    def _find_closest_point(self, position, path):
        """Find index of closest point on path"""
        if len(path) == 0:
            return 0

        min_dist = float('inf')
        closest_idx = 0

        for i, point in enumerate(path):
            dist = np.sqrt((position[0] - point[0])**2 + (position[1] - point[1])**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i

        return closest_idx

    def _normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle


class AckermannMPCNode(Node):
    """ROS2 node implementing MPC for Ackermann steering"""

    def __init__(self):
        super().__init__('ackermann_mpc')

        # Declare parameters (matching robot specifications from SDF)
        self.declare_parameters(
            namespace='',
            parameters=[
                ('wheelbase', 0.136),  # From SDF
                ('max_steer_angle', 0.5235),  # 30 degrees, from SDF
                ('mpc_horizon', 10),
                ('mpc_dt', 0.1),
                ('control_rate', 20.0),
                ('path_lookahead', 1.0),
                ('min_obstacle_distance', 0.3),
                ('enable_obstacle_avoidance', True),
            ]
        )

        # Get parameters
        wheelbase = self.get_parameter('wheelbase').value
        max_steer = self.get_parameter('max_steer_angle').value
        horizon = self.get_parameter('mpc_horizon').value
        dt = self.get_parameter('mpc_dt').value
        self.control_rate = self.get_parameter('control_rate').value
        self.path_lookahead = self.get_parameter('path_lookahead').value
        self.min_obstacle_dist = self.get_parameter('min_obstacle_distance').value
        self.enable_obstacle_avoidance = self.get_parameter('enable_obstacle_avoidance').value

        # Initialize kinematics and MPC
        self.kinematics = AckermannKinematics(wheelbase, max_steer)
        self.mpc = SimpleMPC(self.kinematics, horizon, dt)

        # State variables
        self.current_pose = None
        self.current_velocity = 0.0
        self.target_path = []
        self.obstacle_distances = []

        # Publishers and subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel_mpc', 10)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.path_sub = self.create_subscription(Path, 'plan', self.path_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, 10)

        # Control timer
        self.timer = self.create_timer(1.0 / self.control_rate, self.control_loop)

        self.get_logger().info('Ackermann MPC Controller initialized')
        self.get_logger().info(f'Wheelbase: {wheelbase}m, Max steer: {max_steer}rad')
        self.get_logger().info(f'MPC horizon: {horizon}, dt: {dt}s')

    def odom_callback(self, msg):
        """Update current pose and velocity from odometry"""
        self.current_pose = msg.pose.pose
        self.current_velocity = msg.twist.twist.linear.x

    def path_callback(self, msg):
        """Update target path"""
        self.target_path = []
        for pose_stamped in msg.poses:
            x = pose_stamped.pose.position.x
            y = pose_stamped.pose.position.y

            # Extract yaw from quaternion
            q = pose_stamped.pose.orientation
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            self.target_path.append([x, y, yaw])

        self.get_logger().info(f'Received path with {len(self.target_path)} waypoints', throttle_duration_sec=2.0)

    def scan_callback(self, msg):
        """Update obstacle information from laser scan"""
        if self.enable_obstacle_avoidance:
            # Extract distances in front of robot (±45 degrees)
            ranges = np.array(msg.ranges)
            ranges = ranges[np.isfinite(ranges)]  # Remove inf/nan
            if len(ranges) > 0:
                self.obstacle_distances = ranges[ranges < self.min_obstacle_dist * 2]

    def control_loop(self):
        """Main control loop"""
        if self.current_pose is None or len(self.target_path) == 0:
            return

        # Extract current state
        x = self.current_pose.position.x
        y = self.current_pose.position.y

        # Extract yaw from quaternion
        q = self.current_pose.orientation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        current_state = np.array([x, y, yaw])

        # Compute MPC control
        obstacles = self.obstacle_distances if self.enable_obstacle_avoidance else None
        linear_vel, angular_vel = self.mpc.compute_control(
            current_state, self.target_path, self.current_velocity, obstacles
        )

        # Publish control command
        cmd = Twist()
        cmd.linear.x = float(linear_vel)
        cmd.angular.z = float(angular_vel)
        self.cmd_vel_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AckermannMPCNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
