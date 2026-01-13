#!/usr/bin/env python3
"""
Launch file for Ackermann Controller System
Starts all control nodes with proper topic remapping
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch.conditions import IfCondition


def generate_launch_description():
    # Get package directories
    pkg_ackermann_controller = get_package_share_directory('ackermann_controller')

    # Configuration file
    config_file = os.path.join(
        pkg_ackermann_controller,
        'config',
        'controller.yaml'
    )

    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )

    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Robot namespace'
    )

    enable_mpc_arg = DeclareLaunchArgument(
        'enable_mpc',
        default_value='false',
        description='Enable MPC controller (experimental)'
    )

    enable_twist_stabilizer_arg = DeclareLaunchArgument(
        'enable_twist_stabilizer',
        default_value='true',
        description='Enable twist command stabilization'
    )

    enable_velocity_smoother_arg = DeclareLaunchArgument(
        'enable_velocity_smoother',
        default_value='true',
        description='Enable velocity smoothing with PID'
    )

    # Get launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    namespace = LaunchConfiguration('namespace')
    enable_mpc = LaunchConfiguration('enable_mpc')
    enable_twist_stabilizer = LaunchConfiguration('enable_twist_stabilizer')
    enable_velocity_smoother = LaunchConfiguration('enable_velocity_smoother')

    # =========================================================================
    # Control Pipeline Architecture:
    #
    # [Nav2] -> cmd_vel (unstable) -> [Twist Stabilizer] -> cmd_vel_raw
    #        -> [Velocity Smoother] -> cmd_vel (stable) -> [Hardware/Gazebo]
    #
    # Alternative with MPC:
    # [Nav2] -> plan -> [MPC] -> cmd_vel_mpc -> [Twist Stabilizer] -> ...
    # =========================================================================

    # Twist Stabilizer Node
    # Removes outliers and stabilizes commands from high-level planner
    twist_stabilizer_node = Node(
        package='ackermann_controller',
        executable='twist_stabilizer',
        name='twist_stabilizer',
        namespace=namespace,
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            # Input: unstable commands from Nav2
            ('cmd_vel_unstable', 'cmd_vel_nav'),
            # Output: filtered commands
            ('cmd_vel_raw', 'cmd_vel_filtered'),
            ('odom', 'odom'),
        ],
        output='screen',
        condition=IfCondition(enable_twist_stabilizer)
    )

    # Velocity Smoother Node
    # PID-based acceleration limiting and smooth velocity tracking
    velocity_smoother_node = Node(
        package='ackermann_controller',
        executable='velocity_smoother',
        name='velocity_smoother',
        namespace=namespace,
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            # Input: filtered commands (or direct from Nav2 if stabilizer disabled)
            ('cmd_vel_raw', PythonExpression([
                "'cmd_vel_filtered' if '", enable_twist_stabilizer, "' == 'true' else 'cmd_vel_nav'"
            ])),
            # Output: final smooth commands to hardware
            ('cmd_vel', 'cmd_vel'),
            ('odom', 'odom'),
        ],
        output='screen',
        condition=IfCondition(enable_velocity_smoother)
    )

    # MPC Controller Node (Optional, experimental)
    # Model Predictive Control for advanced path tracking
    mpc_node = Node(
        package='ackermann_controller',
        executable='ackermann_mpc',
        name='ackermann_mpc',
        namespace=namespace,
        parameters=[
            config_file,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('plan', 'plan'),
            ('odom', 'odom'),
            ('scan', 'scan'),
            # MPC output feeds into stabilizer
            ('cmd_vel_mpc', 'cmd_vel_nav'),
        ],
        output='screen',
        condition=IfCondition(enable_mpc)
    )

    # Group all nodes with namespace
    control_group = GroupAction([
        PushRosNamespace(namespace),
        twist_stabilizer_node,
        velocity_smoother_node,
        mpc_node,
    ])

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        namespace_arg,
        enable_mpc_arg,
        enable_twist_stabilizer_arg,
        enable_velocity_smoother_arg,

        # Nodes
        control_group,
    ])
