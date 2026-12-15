#!/usr/bin/env python3
"""Plan with OMPL (RRTConnect) via move_group and execute on fr3_arm, through a few joint-space waypoints."""
import sys
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions

JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
POSES = {
    'ready': [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785],
    'left':  [0.6, -0.4, 0.2, -2.0, 0.1, 1.8, 0.5],
    'right': [-0.6, -0.4, -0.2, -2.0, -0.1, 1.8, 1.0],
}


def goal_for(positions, planner, plan_only):
    req = MotionPlanRequest()
    req.group_name = 'fr3_arm'
    req.pipeline_id = ''
    req.planner_id = planner
    req.num_planning_attempts = 5
    req.allowed_planning_time = 5.0
    req.max_velocity_scaling_factor = 0.3
    req.max_acceleration_scaling_factor = 0.3
    c = Constraints()
    for n, p in zip(JOINTS, positions):
        c.joint_constraints.append(JointConstraint(joint_name=n, position=p, tolerance_above=1e-3,
                                                   tolerance_below=1e-3, weight=1.0))
    req.goal_constraints.append(c)
    g = MoveGroup.Goal()
    g.request = req
    g.planning_options = PlanningOptions(plan_only=plan_only)
    return g


def main():
    rclpy.init()
    node = Node('ompl_plan_execute')
    planner = sys.argv[1] if len(sys.argv) > 1 else 'RRTConnectkConfigDefault'
    names = sys.argv[2:] or ['ready', 'left', 'right', 'ready']
    client = ActionClient(node, MoveGroup, 'move_action')
    if not client.wait_for_server(timeout_sec=30):
        node.get_logger().error('move_action not available'); return 1
    ok = True
    for name in names:
        fut = client.send_goal_async(goal_for(POSES[name], planner, False))
        rclpy.spin_until_future_complete(node, fut)
        handle = fut.result()
        if not handle.accepted:
            node.get_logger().error(f'{name}: rejected'); ok = False; break
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res_fut)
        code = res_fut.result().result.error_code.val
        t = res_fut.result().result.planning_time
        node.get_logger().info(f'{name}: error_code={code} (1=SUCCESS) planning_time={t:.3f}s')
        if code != 1:
            ok = False; break
    node.destroy_node(); rclpy.shutdown()
    return 0 if ok else 2


if __name__ == '__main__':
    sys.exit(main())
