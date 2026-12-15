# source this before any Franka sim command so it cannot see (or collide with) other ROS 2 stacks:
#   source src/franka_sim_bringup/scripts/sim_env.sh
# Domain 63 is unused by the other workspaces here (41-43, 55, 77-79, 91); localhost-only also stops
# discovery over the network. Override with FRANKA_SIM_DOMAIN if 63 is ever taken.
export ROS_DOMAIN_ID="${FRANKA_SIM_DOMAIN:-63}"
export ROS_LOCALHOST_ONLY=1
