"""Franka FR3 pick and place in Gazebo Harmonic, with a Gazebo-rendered overhead RGB-D camera.

  source src/franka_sim_bringup/scripts/sim_env.sh
  ros2 launch franka_sim_bringup franka_gazebo_pick_place.launch.py            # headless (default)
  ros2 launch franka_sim_bringup franka_gazebo_pick_place.launch.py headless:=false   # Gazebo GUI + RViz
  ros2 service call /bt/run_pick_place std_srvs/srv/Trigger

Headless runs `gz sim -s --headless-rendering`, so the camera sensor renders through EGL with no display.
The arm is position-controlled through gz_ros2_control and has no hand model, so IK targets fr3_link8 and
the gripper is the instant-success fake action server: the cubes are real rigid bodies but are not grasped.
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HAND_TCP_OFFSET = 0.1034  # fr3_link8 -> fr3_hand_tcp, added to IK targets because there is no hand


def _yaml(pkg, rel):
    with open(os.path.join(get_package_share_directory(pkg), rel)) as f:
        return yaml.safe_load(f)


def _setup(context):
    headless = context.perform_substitution(LaunchConfiguration('headless')) == 'true'
    detect = context.perform_substitution(LaunchConfiguration('detect_color'))
    share = get_package_share_directory('franka_sim_bringup')
    sim = {'use_sim_time': True}

    doc = xacro.process_file(
        os.path.join(get_package_share_directory('franka_gazebo_bringup'), 'urdf', 'franka_arm.gazebo.xacro'),
        mappings={'robot_type': 'fr3', 'hand': 'false', 'gazebo': 'true', 'ee_id': 'franka_hand',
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
    controllers = {
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['fr3_arm_controller'],
            'fr3_arm_controller': {
                'action_ns': 'follow_joint_trajectory', 'type': 'FollowJointTrajectory', 'default': True,
                'joints': [f'fr3_joint{i}' for i in range(1, 8)]}}}
    execution = {'moveit_manage_controllers': True,
                 'trajectory_execution.allowed_execution_duration_scaling': 1.5,
                 'trajectory_execution.allowed_goal_duration_margin': 1.0,
                 'trajectory_execution.allowed_start_tolerance': 0.05}
    monitor = {'publish_planning_scene': True, 'publish_geometry_updates': True,
               'publish_state_updates': True, 'publish_transforms_updates': True}

    spawn = Node(package='ros_gz_sim', executable='create', arguments=['-topic', '/robot_description'],
                 output='log')
    spawners = [
        Node(package='controller_manager', executable='spawner', output='log',
             arguments=['joint_state_broadcaster', '--controller-manager-timeout', '60']),
        Node(package='controller_manager', executable='spawner', output='log',
             arguments=['fr3_arm_controller', '--controller-manager-timeout', '60',
                        '--param-file', os.path.join(share, 'config', 'position_controller.yaml')])]
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='log',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   '/camera_head/image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera_head/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/camera_head/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                   '/camera_head/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
                   '/camera_side@sensor_msgs/msg/Image[gz.msgs.Image'],
        remappings=[('/camera_head/image', '/camera_head/color/image_raw'),
                    ('/camera_head/depth_image', '/camera_head/depth/image_rect_raw'),
                    ('/camera_head/points', '/camera_head/depth/points'),
                    ('/camera_side', '/camera_side/image_raw')])
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[robot_description, sim]),
        spawn, bridge,
        Node(package='moveit_ros_move_group', executable='move_group', output='screen',
             parameters=[robot_description, semantic, kinematics, ompl, execution, controllers, monitor, sim]),
        # the camera frame is the optical frame (z forward = world -Z, x right = +Y, y down = +X)
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--x', '0.40', '--y', '0', '--z', '0.90', '--qx', '0.7071068', '--qy', '0.7071068',
                        '--qz', '0', '--qw', '0', '--frame-id', 'fr3_link0',
                        '--child-frame-id', 'camera_head_depth_optical_frame']),
        Node(package='tf2_ros', executable='static_transform_publisher', output='log',
             arguments=['--frame-id', 'fr3_link0', '--child-frame-id', 'base_link']),
        Node(package='franka_sim_bringup', executable='fake_gripper_action_server.py', output='log',
             parameters=[sim]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('franka_perception'), 'launch', 'perception.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('franka_bt_planner'), 'launch', 'bt_planner.launch.py')),
            launch_arguments={'detect_color': detect, 'tip_link': 'fr3_link8',
                              'tip_offset_z': str(HAND_TCP_OFFSET)}.items()),
    ]
    if not headless:
        nodes.append(Node(package='rviz2', executable='rviz2', output='log',
                          arguments=['-d', os.path.join(share, 'rviz', 'moveit_planning.rviz')],
                          parameters=[robot_description, semantic, ompl, kinematics, sim]))
    return nodes + [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawners))]


def generate_launch_description():
    share = get_package_share_directory('franka_sim_bringup')
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join([
        os.path.dirname(get_package_share_directory('franka_description')),
        get_package_share_directory('franka_gazebo_bringup')])
    # The apt gz_ros2_control for Humble links Ignition Fortress, but ros_gz and `gz sim` here are Harmonic.
    # Point GZ_ROS2_CONTROL_PREFIX at a Harmonic build of gz_ros2_control (humble branch, GZ_VERSION=harmonic).
    gz_ctrl = os.environ.get('GZ_ROS2_CONTROL_PREFIX', '')
    if gz_ctrl:
        os.environ['AMENT_PREFIX_PATH'] = gz_ctrl + os.pathsep + os.environ.get('AMENT_PREFIX_PATH', '')
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join(
        [p for p in (os.path.join(gz_ctrl, 'lib') if gz_ctrl else '/opt/ros/humble/lib',
                     os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')) if p])
    world = os.path.join(share, 'worlds', 'pick_place.sdf')
    gz_headless = ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '--headless-rendering', world], output='log',
                                 condition=IfCondition(LaunchConfiguration('headless')))
    gz_gui = ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='log',
                            condition=UnlessCondition(LaunchConfiguration('headless')))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true', description='true = no Gazebo GUI, no RViz'),
        DeclareLaunchArgument('detect_color', default_value='red'),
        gz_headless, gz_gui, OpaqueFunction(function=_setup),
    ])
