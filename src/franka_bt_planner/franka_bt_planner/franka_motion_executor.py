"""Franka FR3 motion executor with the interface the BT leaves expect.

Drop-in for franka_llm_planner's UR-based MotionExecutor: MoveIt (OMPL) on the
`fr3_arm` group, IK through /compute_ik, GripperCommand on
/gripper_controller/gripper_cmd. The node spins in another thread, so every wait
here polls futures instead of spinning.
"""
import math
import time

from control_msgs.action import GripperCommand
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK
from rclpy.action import ActionClient

ARM_GROUP = "fr3_arm"
BASE_FRAME = "fr3_link0"
TIP_LINK = "fr3_hand_tcp"
ARM_JOINTS = [f"fr3_joint{i}" for i in range(1, 8)]
NAMED_POSES = {
    "home": [0.0, -math.pi / 4, 0.0, -3 * math.pi / 4, 0.0, math.pi / 2, math.pi / 4],
    "ready": [0.0, -0.5, 0.0, -2.2, 0.0, 1.7, math.pi / 4],
}
GRIPPER_OPEN = 0.04    # per-finger metres
GRIPPER_CLOSED = 0.0
PREGRASP_HEIGHT = 0.12
LIFT_HEIGHT = 0.15
SPEED_SCALE = 0.3
# hand_tcp pointing straight down: 180 degrees about X
DOWN = (1.0, 0.0, 0.0, 0.0)


class FrankaMotionExecutor:
    def __init__(self, node):
        self._node = node
        self._log = node.get_logger()
        self._move = ActionClient(node, MoveGroup, "/move_action")
        self._gripper = ActionClient(node, GripperCommand, "/gripper_controller/gripper_cmd")
        self._ik = node.create_client(GetPositionIK, "/compute_ik")
        self._tip = node.get_parameter("tip_link").value if node.has_parameter("tip_link") else TIP_LINK
        self._tip_dz = node.get_parameter("tip_offset_z").value if node.has_parameter("tip_offset_z") else 0.0

    # -- helpers -----------------------------------------------------------
    @staticmethod
    def _wait(future, timeout):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                return False
            time.sleep(0.02)
        return True

    def _group(self, group):
        return ARM_GROUP if group in ("arm", ARM_GROUP) else group

    def _move_joints(self, joints, values, timeout=60.0):
        if not self._move.wait_for_server(timeout_sec=5.0):
            self._log.error("/move_action not available.")
            return False
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = ARM_GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = SPEED_SCALE
        req.max_acceleration_scaling_factor = SPEED_SCALE
        cs = Constraints()
        for name, value in zip(joints, values):
            jc = JointConstraint()
            jc.joint_name, jc.position = name, float(value)
            jc.tolerance_above = jc.tolerance_below = 0.01
            jc.weight = 1.0
            cs.joint_constraints.append(jc)
        req.goal_constraints.append(cs)
        send = self._move.send_goal_async(goal)
        if not self._wait(send, 10.0) or not send.result().accepted:
            self._log.error("MoveGroup goal not accepted.")
            return False
        res = send.result().get_result_async()
        if not self._wait(res, timeout):
            self._log.error("MoveGroup timed out.")
            return False
        code = res.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self._log.error(f"MoveGroup failed, error code {code}.")
        return code == MoveItErrorCodes.SUCCESS

    def _solve_ik(self, pose):
        if not self._ik.wait_for_service(timeout_sec=5.0):
            self._log.error("/compute_ik not available.")
            return None
        req = GetPositionIK.Request()
        req.ik_request.group_name = ARM_GROUP
        req.ik_request.ik_link_name = self._tip
        req.ik_request.pose_stamped = pose
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 1
        fut = self._ik.call_async(req)
        if not self._wait(fut, 5.0):
            return None
        res = fut.result()
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            self._log.error(f"IK failed (code {res.error_code.val}).")
            return None
        js = res.solution.joint_state
        return [js.position[js.name.index(j)] for j in ARM_JOINTS]

    def _pose(self, x, y, z):
        p = PoseStamped()
        p.header.frame_id = BASE_FRAME
        p.pose.position.x, p.pose.position.y, p.pose.position.z = float(x), float(y), float(z) + self._tip_dz
        (p.pose.orientation.x, p.pose.orientation.y,
         p.pose.orientation.z, p.pose.orientation.w) = DOWN
        return p

    def _gripper_goal(self, position, effort=10.0, timeout=10.0):
        if not self._gripper.wait_for_server(timeout_sec=5.0):
            self._log.warn("Gripper action server not ready.")
            return False
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = float(position), float(effort)
        send = self._gripper.send_goal_async(goal)
        if not self._wait(send, timeout) or not send.result().accepted:
            return False
        res = send.result().get_result_async()
        return self._wait(res, timeout)

    def wait_for_servers(self, timeout=15.0):
        move_ok = self._move.wait_for_server(timeout_sec=timeout)
        grip_ok = self._gripper.wait_for_server(timeout_sec=timeout)
        ik_ok = self._ik.wait_for_service(timeout_sec=timeout)
        if not (move_ok and grip_ok and ik_ok):
            self._log.error(f"Servers missing: move={move_ok} gripper={grip_ok} ik={ik_ok}")
        return move_ok and grip_ok and ik_ok

    # -- interface used by the BT leaves ------------------------------------
    def move_to_named_pose(self, group_name, pose_name):
        self._log.info(f"[FrankaMotionExecutor] named pose {pose_name}")
        values = NAMED_POSES.get(pose_name)
        if values is None:
            self._log.error(f"Unknown pose '{pose_name}'. Known: {list(NAMED_POSES)}")
            return False
        return self._move_joints(ARM_JOINTS, values)

    def move_to_pose(self, pose, group="arm"):
        joints = self._solve_ik(pose)
        return joints is not None and self._move_joints(ARM_JOINTS, joints)

    def _move_xyz(self, x, y, z):
        return self.move_to_pose(self._pose(x, y, z))

    def open_gripper(self, *_, **__):
        return self._gripper_goal(GRIPPER_OPEN)

    def close_gripper(self, *_, **__):
        return self._gripper_goal(GRIPPER_CLOSED)

    def compliant_close_gripper(self, max_effort=5.0, **_):
        return self._gripper_goal(GRIPPER_CLOSED, effort=max_effort)

    def compliant_pick(self, task):
        return self._pick(task)

    def _pick(self, task):
        x, y, z = task["object_x"], task["object_y"], task["object_z"]
        self._log.info(f"[FrankaMotionExecutor] pick at ({x:.2f}, {y:.2f}, {z:.2f})")
        return (self.open_gripper()
                and self._move_xyz(x, y, z + PREGRASP_HEIGHT)
                and self._move_xyz(x, y, z)
                and self.close_gripper()
                and self._move_xyz(x, y, z + LIFT_HEIGHT))

    def _place(self, task):
        x, y, z = task["x"], task["y"], task["z"]
        self._log.info(f"[FrankaMotionExecutor] place at ({x:.2f}, {y:.2f}, {z:.2f})")
        return (self._move_xyz(x, y, z + PREGRASP_HEIGHT)
                and self._move_xyz(x, y, z)
                and self.open_gripper()
                and self._move_xyz(x, y, z + PREGRASP_HEIGHT))

    def execute_task_list(self, tasks):
        for task in tasks:
            action = task.get("action")
            if action == "pick":
                ok = self._pick(task)
            elif action == "place":
                ok = self._place(task)
            elif action == "move_to_named_pose":
                ok = self.move_to_named_pose(ARM_GROUP, task.get("pose_name", "home"))
            elif action == "open_gripper":
                ok = self.open_gripper()
            elif action == "close_gripper":
                ok = self.close_gripper()
            else:
                self._log.error(f"Unsupported task action '{action}'.")
                ok = False
            if not ok:
                return False
        return True
