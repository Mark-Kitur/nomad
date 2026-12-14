#!/usr/bin/env python3
"""
Send goals from RViz (2D Goal Pose tool) through the coordination layer.

Runs in the robot namespace:
    /<robot>/goal_pose  ->  /<robot>/navigation_gateway/navigate
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node

from multi_robot_coordination.srv import NavigateGoal


class GoalRelay(Node):

    def __init__(self):
        super().__init__('goal_relay')
        self.declare_parameter('map_frame', 'map')
        self.map_frame = str(self.get_parameter('map_frame').value)

        self.client = self.create_client(
            NavigateGoal, 'navigation_gateway/navigate')
        self.subscription = self.create_subscription(
            PoseStamped, 'goal_pose', self.on_goal, 10)

        self.busy = False
        self.get_logger().info(
            'Goal relay ready: goals on goal_pose go through the '
            'coordination layer')

    def on_goal(self, msg):
        if self.busy:
            self.get_logger().warn(
                'Ignoring goal: the previous goal is still being executed '
                'or waiting for an entrance')
            return

        if not self.client.service_is_ready():
            self.get_logger().error(
                'Navigation gateway is not available; is the coordination '
                'launch running?')
            return

        goal = PoseStamped()
        goal.header = msg.header
        goal.pose = msg.pose
        if not goal.header.frame_id:
            goal.header.frame_id = self.map_frame

        request = NavigateGoal.Request()
        request.navigation_type = NavigateGoal.Request.NAVIGATE_TO_POSE
        request.area_id = ''
        request.goal_pose = goal

        self.busy = True
        self.get_logger().info(
            f'Sending goal ({goal.pose.position.x:.2f}, '
            f'{goal.pose.position.y:.2f}) to the coordination layer')
        self.client.call_async(request).add_done_callback(self.on_done)

    def on_done(self, future):
        self.busy = False
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Gateway call failed: {exc}')
            return

        if result.accepted:
            self.get_logger().info(f'Goal finished: {result.message}')
        else:
            self.get_logger().error(f'Goal failed: {result.message}')


def main(args=None):
    rclpy.init(args=args)
    node = GoalRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()