from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("sim_time_timer", default_value="false",
                              description="Tick the control loop on /clock instead of the wall clock"),
        Node(
            package="franka_force_control",
            executable="joint_impedance_controller",
            name="joint_impedance_controller",
            output="screen",
            parameters=[{
                "joint_names": [
                    "fr3_joint1", "fr3_joint2", "fr3_joint3", "fr3_joint4", "fr3_joint5", "fr3_joint6", "fr3_joint7",
                ],
                "stiffness": [80.0, 80.0, 80.0, 80.0, 30.0, 20.0, 10.0],
                "damping": [8.0, 8.0, 8.0, 8.0, 3.0, 2.0, 1.0],
                "effort_limits": [87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0],
                "publish_rate_hz": 200.0,
                "velocity_lpf_alpha": 0.15,
                "velocity_clamp": 3.0,
                "debug_logging": False,
                "debug_log_period_ms": 200,
                "use_sim_time": True,
                "sim_time_timer": ParameterValue(LaunchConfiguration("sim_time_timer"), value_type=bool),
            }],
        ),
    ])
