"""Franka FR3 + MoveIt + RViz (MotionPlanning panel on) on mock hardware, position controller, fake gripper.

  headless:=true skips RViz.

  ros2 launch franka_sim_bringup franka_moveit.launch.py
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _yaml(pkg, rel):
    with open(os.path.join(get_package_share_directory(pkg), rel)) as f:
        return yaml.safe_load(f)


def generate_launch_description():
    load_gripper = LaunchConfiguration('load_gripper')
    # Upstream brings up move_group, ros2_control and controllers; we replace only its RViz.
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('franka_fr3_moveit_config'), 'launch', 'moveit.launch.py'])),
        launch_arguments={'robot_ip': 'dont-care', 'use_fake_hardware': 'true',
                          'fake_sensor_commands': 'true', 'load_gripper': load_gripper,
                          'use_rviz': 'false'}.items())

    urdf = Command([FindExecutable(name='xacro'), ' ',
                    os.path.join(get_package_share_directory('franka_bringup'), 'urdf', 'franka_arm.urdf.xacro'),
                    ' hand:=', load_gripper, ' robot_type:=fr3 robot_ip:=dont-care ee_id:=franka_hand',
                    ' use_fake_hardware:=true fake_sensor_commands:=true'])
    srdf = Command([FindExecutable(name='xacro'), ' ',
                    os.path.join(get_package_share_directory('franka_description'), 'robots', 'fr3', 'fr3.srdf.xacro'),
                    ' hand:=', load_gripper, ' ee_id:=franka_hand'])
    ompl = {'move_group': {'planning_plugin': 'ompl_interface/OMPLPlanner',
                           **_yaml('franka_fr3_moveit_config', 'config/ompl_planning.yaml')}}
    # The SRDF virtual joint is world -> base, but the mock-hardware URDF only creates 'world' with gazebo:=true.
    world_tf = Node(package='tf2_ros', executable='static_transform_publisher', name='world_to_base',
                    arguments=['--frame-id', 'world', '--child-frame-id', 'base'])
    fake_gripper = Node(package='franka_sim_bringup', executable='fake_gripper_action_server.py',
                        name='fake_gripper_action_server', output='log')
    # Upstream spawns an effort controller, which mock hardware cannot follow; swap it for position mode.
    pos_yaml = os.path.join(get_package_share_directory('franka_sim_bringup'), 'config', 'position_controller.yaml')
    use_position = TimerAction(period=12.0, actions=[ExecuteProcess(output='log', cmd=[
        'bash', '-c',
        'ros2 control switch_controllers --deactivate fr3_arm_controller; '
        'ros2 control unload_controller fr3_arm_controller; '
        'ros2 run controller_manager spawner fr3_arm_controller --param-file ' + pos_yaml])])
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='log',
        condition=UnlessCondition(LaunchConfiguration('headless')),
        arguments=['-d', os.path.join(get_package_share_directory('franka_sim_bringup'),
                                      'rviz', 'moveit_planning.rviz')],
        parameters=[{'robot_description': ParameterValue(urdf, value_type=str)},
                    {'robot_description_semantic': ParameterValue(srdf, value_type=str)},
                    ompl, _yaml('franka_fr3_moveit_config', 'config/kinematics.yaml')])
    return LaunchDescription([
        DeclareLaunchArgument('load_gripper', default_value='true'),
        DeclareLaunchArgument('headless', default_value='false', description='true = no RViz'),
        moveit, world_tf, fake_gripper, use_position, rviz,
    ])
