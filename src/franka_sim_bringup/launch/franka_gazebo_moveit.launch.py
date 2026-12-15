"""Franka FR3 in Gazebo Harmonic + MoveIt (OMPL) + optional RViz, position-controlled arm.

  ros2 launch franka_sim_bringup franka_gazebo_moveit.launch.py            # Gazebo GUI + RViz
  ros2 launch franka_sim_bringup franka_gazebo_moveit.launch.py headless:=true

Gazebo uses gz_ros2_control's position interface (not the Franka effort plugin) so a
JointTrajectoryController can follow MoveIt trajectories. Needs the Harmonic build of gz_ros2_control.
"""
import os
import xml.dom.minidom

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import UnlessCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _yaml(pkg, rel):
    with open(os.path.join(get_package_share_directory(pkg), rel)) as f:
        return yaml.safe_load(f)


def _setup(context):
    headless = context.perform_substitution(LaunchConfiguration('headless')) == 'true'
    sim = {'use_sim_time': True}

    xacro_file = os.path.join(get_package_share_directory('franka_gazebo_bringup'),
                              'urdf', 'franka_arm.gazebo.xacro')
    doc = xacro.process_file(xacro_file, mappings={
        'robot_type': 'fr3', 'hand': 'false', 'gazebo': 'true', 'ee_id': 'franka_hand',
        'gazebo_effort': 'false'})
    robot_description = {'robot_description': doc.toxml()}
    srdf = xacro.process_file(
        os.path.join(get_package_share_directory('franka_description'), 'robots', 'fr3', 'fr3.srdf.xacro'),
        mappings={'hand': 'false', 'ee_id': 'franka_hand'}).toxml()
    semantic = {'robot_description_semantic': srdf}

    ompl = {'move_group': {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                            'default_planner_request_adapters/ResolveConstraintFrames '
                            'default_planner_request_adapters/FixWorkspaceBounds '
                            'default_planner_request_adapters/FixStartStateBounds '
                            'default_planner_request_adapters/FixStartStateCollision '
                            'default_planner_request_adapters/FixStartStatePathConstraints',
        'start_state_max_bounds_error': 0.1,
        **_yaml('franka_fr3_moveit_config', 'config/ompl_planning.yaml')}}
    kinematics = _yaml('franka_fr3_moveit_config', 'config/kinematics.yaml')
    moveit_controllers = {
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['fr3_arm_controller'],
            'fr3_arm_controller': {
                'action_ns': 'follow_joint_trajectory', 'type': 'FollowJointTrajectory', 'default': True,
                'joints': [f'fr3_joint{i}' for i in range(1, 8)]}}}
    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.5,
        'trajectory_execution.allowed_goal_duration_margin': 1.0,
        'trajectory_execution.allowed_start_tolerance': 0.05}
    monitor = {'publish_planning_scene': True, 'publish_geometry_updates': True,
               'publish_state_updates': True, 'publish_transforms_updates': True}

    share = get_package_share_directory('franka_sim_bringup')
    spawner_args = ['joint_state_broadcaster', '--controller-manager-timeout', '60']
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[robot_description, sim], output='log'),
        Node(package='ros_gz_sim', executable='create', arguments=['-topic', '/robot_description'],
             output='log'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='log'),
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[robot_description, semantic, kinematics, ompl, trajectory_execution,
                         moveit_controllers, monitor, sim]),
    ]
    if not headless:
        nodes.append(Node(
            package='rviz2', executable='rviz2', output='log',
            arguments=['-d', os.path.join(share, 'rviz', 'moveit_planning.rviz')],
            parameters=[robot_description, semantic, ompl, kinematics, sim]))
    return nodes, spawner_args, share


def generate_launch_description():
    def build(context):
        nodes, jsb_args, share = _setup(context)
        spawn = nodes[1]
        controllers = [
            Node(package='controller_manager', executable='spawner', arguments=jsb_args, output='log'),
            Node(package='controller_manager', executable='spawner',
                 arguments=['fr3_arm_controller', '--controller-manager-timeout', '60',
                            '--param-file', os.path.join(share, 'config', 'position_controller.yaml')],
                 output='log')]
        return nodes + [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=controllers))]

    headless = LaunchConfiguration('headless')
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join([
        os.path.dirname(get_package_share_directory('franka_description')),
        get_package_share_directory('franka_gazebo_bringup')])
    gz = IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={'gz_args': ['empty.sdf -r ', LaunchConfiguration('gz_extra')]}.items())
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='true = no RViz, no Gazebo GUI'),
        DeclareLaunchArgument('gz_extra', default_value='', description='extra gz sim args, e.g. -s for server only'),
        gz, OpaqueFunction(function=build),
        RegisterEventHandler(OnShutdown(on_shutdown=[
            ExecuteProcess(cmd=['pkill', '-SIGINT', '-f', 'gz sim'], name='gz_sim_graceful_shutdown')])),
    ])
