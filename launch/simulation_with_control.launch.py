#!/usr/bin/env python3
"""
Complete simulation launch with control system
Launches Gazebo + Robot + Control nodes for testing
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # Get package directories
    pkg_ackermann_controller = get_package_share_directory('ackermann_controller')
    pkg_mentorpia1_simulator = get_package_share_directory('mentorpia1_simulator')

    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time'
    )

    world_arg = DeclareLaunchArgument(
        'world',
        default_value='test_map',
        description='World to load (test_map, blender_map, final_map)'
    )

    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='true',
        description='Launch RViz for visualization'
    )

    # Get configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_name = LaunchConfiguration('world')
    enable_rviz = LaunchConfiguration('enable_rviz')

    # World file path
    world_file = [
        pkg_mentorpia1_simulator,
        '/worlds/',
        world_name,
        '.world'
    ]

    # Include Gazebo simulation launch
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mentorpia1_simulator, 'launch', 'gazebo_ackermann.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world_file,
        }.items()
    )

    # Include control system launch
    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ackermann_controller, 'launch', 'ackermann_control.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'enable_twist_stabilizer': 'true',
            'enable_velocity_smoother': 'true',
            'enable_mpc': 'false',  # Disable MPC by default, use Nav2
        }.items()
    )

    # Optional: RViz launch
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_mentorpia1_simulator, 'launch', 'rviz.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items(),
        condition=IfCondition(enable_rviz)
    )

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        world_arg,
        enable_rviz_arg,

        # Launch files
        gazebo_launch,
        control_launch,
        # rviz_launch,  # Uncomment if rviz.launch.py exists
    ])


# Import after function definition
from launch.conditions import IfCondition
