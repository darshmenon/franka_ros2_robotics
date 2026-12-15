"""Franka FR3 + MoveIt + RViz on mock hardware (no robot, no simulator).

  ros2 launch franka_sim_bringup franka_moveit.launch.py
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('franka_fr3_moveit_config'), 'launch', 'moveit.launch.py'])),
        launch_arguments={'robot_ip': 'dont-care',
                          'use_fake_hardware': 'true',
                          'fake_sensor_commands': 'true',
                          'load_gripper': LaunchConfiguration('load_gripper')}.items())
    return LaunchDescription([
        DeclareLaunchArgument('load_gripper', default_value='true'),
        moveit,
    ])
