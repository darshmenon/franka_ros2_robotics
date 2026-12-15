"""Franka FR3 on mock hardware plus a joint-slider window.

  ros2 launch franka_sim_bringup franka_sliders.launch.py

In the slider window pick the controller manager and fr3_arm_controller, press the
power button, then move the sliders.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution(
        [FindPackageShare('franka_sim_bringup'), 'launch', 'franka_moveit.launch.py'])))
    sliders = Node(package='rqt_joint_trajectory_controller',
                   executable='rqt_joint_trajectory_controller', output='screen')
    return LaunchDescription([bringup, TimerAction(period=15.0, actions=[sliders])])
