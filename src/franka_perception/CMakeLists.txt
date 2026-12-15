cmake_minimum_required(VERSION 3.8)
project(franka_perception)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# -----------------------------------------------------------------------
# Python package (object_detector_node — colour + YOLO)
# -----------------------------------------------------------------------
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  franka_perception/object_detector_node.py
  franka_perception/vlm_grounding_node.py
  franka_perception/label_target_node.py
  franka_perception/object_reconstructor_node.py
  franka_perception/reconstruct_sweep_node.py
  franka_perception/ply_viewer_node.py
  franka_perception/policy_visualizer_node.py
  franka_perception/scene_audit_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# -----------------------------------------------------------------------
# Shared install dirs
# -----------------------------------------------------------------------
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_package()
