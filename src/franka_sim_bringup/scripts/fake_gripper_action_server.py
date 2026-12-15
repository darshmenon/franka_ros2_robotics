#!/usr/bin/env python3
"""Instant-success GripperCommand servers for mock hardware (MoveIt's and the BT planner's names)."""
import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionServer
from rclpy.node import Node


class FakeGripper(Node):
    def __init__(self):
        super().__init__('fake_gripper_action_server')
        self.position = 0.04
        self._servers = [ActionServer(self, GripperCommand, name, self.execute)
                         for name in ('/gripper_controller/gripper_cmd', '/franka_gripper/gripper_action')]

    def execute(self, goal_handle):
        self.position = goal_handle.request.command.position
        goal_handle.succeed()
        result = GripperCommand.Result()
        result.position = self.position
        result.reached_goal = True
        return result


def main():
    rclpy.init()
    rclpy.spin(FakeGripper())


if __name__ == '__main__':
    main()
