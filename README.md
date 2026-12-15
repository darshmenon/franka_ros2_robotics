# Franka ROS 2 Robotics

A ROS 2 Humble workspace for the Franka Emika FR3, laid out like
[xarm_ros2_robotics](https://github.com/darshmenon/xarm_ros2_robotics). The robot description, controllers, MoveIt
config and Gazebo bringup come from upstream [franka_ros2](https://github.com/frankaemika/franka_ros2)
(branch `humble`), pulled in by `franka.repos` instead of being copied here.

## Packages

| Package | Purpose |
|---|---|
| `franka_sim_bringup` | FR3 + MoveIt + RViz on mock hardware, and a joint-slider window |

## Install

```bash
git clone <this repo> franka_ros2_robotics && cd franka_ros2_robotics
vcs import src < franka.repos
rosdep install --from-paths src --ignore-src -r -y
source /opt/ros/humble/setup.bash        # use system Python 3.10, not a venv
colcon build --symlink-install
source install/setup.bash
```

`franka_ros2` needs `libfranka`. See the upstream README if rosdep cannot resolve it.

## Run

```bash
ros2 launch franka_sim_bringup franka_moveit.launch.py      # RViz + MoveIt, mock hardware
ros2 launch franka_sim_bringup franka_sliders.launch.py     # same, plus joint sliders
```

In the slider window pick the controller manager and `fr3_arm_controller`, press the power
button, and move the sliders.

Gazebo Harmonic is provided by upstream `franka_gazebo_bringup`
(`gazebo_franka_arm_example_controller.launch.py`); it is not wrapped here yet.

## Status

Scaffold only: the launch files compile, but **nothing has been built or run**. First step is the build above.
