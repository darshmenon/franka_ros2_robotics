"""Headless Franka pick and place from a depth camera, on mock hardware.

  source src/franka_sim_bringup/scripts/sim_env.sh
  ros2 launch franka_sim_bringup franka_pick_place_sim.launch.py
  ros2 service call /bt/run_pick_place std_srvs/srv/Trigger {}

A synthetic overhead RGB-D camera (colour, depth, camera_info, point cloud) feeds the franka_perception
colour+depth detector; the behaviour tree picks the detected cube and places it. objects: "colour:x:y:edge".
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include(pkg, name, args=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(pkg), 'launch', name])),
        launch_arguments=(args or {}).items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('detect_color', default_value='red'),
        DeclareLaunchArgument('headless', default_value='true'),
        _include('franka_sim_bringup', 'franka_moveit.launch.py', {'headless': LaunchConfiguration('headless')}),
        # The perception stack was written against a UR frame name.
        Node(package='tf2_ros', executable='static_transform_publisher', name='base_link_alias',
             arguments=['--frame-id', 'fr3_link0', '--child-frame-id', 'base_link']),
        Node(package='franka_sim_bringup', executable='synthetic_rgbd_camera.py', name='synthetic_rgbd_camera',
             output='log', parameters=[{'objects': ['red:0.45:0.05:0.04', 'blue:0.40:-0.20:0.04']}]),
        _include('franka_perception', 'perception.launch.py'),
        _include('franka_bt_planner', 'bt_planner.launch.py', {'detect_color': LaunchConfiguration('detect_color')}),
    ])
