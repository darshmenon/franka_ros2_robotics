# Franka ROS 2 Robotics

A ROS 2 Humble workspace for the Franka Emika FR3, laid out like
[xarm_ros2_robotics](https://github.com/darshmenon/xarm_ros2_robotics). The robot description, controllers, MoveIt
config and Gazebo bringup come from upstream [franka_ros2](https://github.com/frankaemika/franka_ros2)
(branch `humble`), pulled in by `franka.repos` instead of being copied here.

## Packages

| Package | Purpose |
|---|---|
| `franka_sim_bringup` | FR3 + MoveIt + RViz on mock hardware, joint sliders, synthetic RGB-D camera, detection-driven pick and place |
| `franka_bt_planner` | py_trees behaviour tree and `FrankaMotionExecutor` (MoveIt + gripper) |
| `franka_perception` | colour + depth object detector publishing `/detected_objects` |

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

## Headless pick and place (depth camera + point cloud)

```bash
source /opt/ros/humble/setup.bash
source install/local_setup.bash                         # not setup.bash: it chains other workspaces
source src/franka_sim_bringup/scripts/sim_env.sh        # ROS_DOMAIN_ID=63, localhost only
ros2 launch franka_sim_bringup franka_pick_place_sim.launch.py          # headless, detect red
ros2 service call /bt/run_pick_place std_srvs/srv/Trigger
```

The synthetic overhead camera publishes `/camera_head/*` (colour, depth, info, point cloud). The detector
turns it into `/detected_objects`, and the behaviour tree picks the red cube and places it. There is no
physics, so nothing is really grasped. Measured on mock hardware (not re-run, treat as unverified): detected centres within about 3 mm of
the true cube positions, gripper tip within about 5 mm of the pick and place targets.

![arm](docs/media/arm_pick_place.gif)
![top and side](docs/media/pick_place_tcp.gif)

## Headless Gazebo pick and place (Gazebo camera)

```bash
export GZ_ROS2_CONTROL_PREFIX=<install prefix of a Harmonic build of gz_ros2_control>
source src/franka_sim_bringup/scripts/sim_env.sh
ros2 launch franka_sim_bringup franka_gazebo_pick_place.launch.py          # headless: gz sim -s --headless-rendering
ros2 service call /bt/run_pick_place std_srvs/srv/Trigger
```

Gazebo Harmonic renders the overhead RGB-D camera and a side camera (`/camera_side/image_raw`); the same
detector and behaviour tree run on top. The apt `gz_ros2_control` for Humble links Ignition Fortress, so a
Harmonic build (humble branch, `GZ_VERSION=harmonic`) is needed. The arm has no hand model and the gripper is
a fake action server, so the cubes are rigid bodies but are not grasped.

![gazebo](docs/media/gazebo_pick_place.gif)

## Status

Runs on mock hardware: MoveIt plan and execute, headless pick and place from the depth camera. A headless Gazebo pick and place launch exists but is untested. There is no
Franka MTC server yet.
