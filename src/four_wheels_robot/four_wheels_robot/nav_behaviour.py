import math

import py_trees
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

BIN_POSES = {
    "cam_point":         (01.06,  0.18, 0),
    "plastic_pickup":    (-0.12,  -2.42, 3.142),
    "organic_pickup":    (-0.12,   -1.35, 3.142),
    "metal_pickup":      (-0.15,   -1.33, 3.142),
    "plastic_droppoint": (-0.11,  -0.63, 3.142),
    "organic_droppoint": (-0.60,  0.02, 4.71),
    "metal_droppoint":   (-1.14,  0.06, 4.71),
    "entry_gate":        (-4.15,   -0.09,  0),
    "extra_point":             (-1.1202,  -1.5486, 0.0),
#    "align_point":    (-2.53, -1.78, 3.142),
}


class NavigateToBin(py_trees.behaviour.Behaviour):
    """Sends a NavigateToPose goal and stays RUNNING until Nav2 finishes."""

    def __init__(self, name, node, x, y, yaw):
        super().__init__(name)
        self.node = node
        self.x, self.y, self.yaw = x, y, yaw
        self.client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._reset()

    def _reset(self):
        self.send_future = None
        self.result_future = None
        self.goal_handle = None

    def initialise(self):
        """Runs once each time this behaviour starts: send the goal."""
        self._reset()
        if not self.client.server_is_ready():
            self.feedback_message = "navigate_to_pose server not ready"
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.x
        goal.pose.pose.position.y = self.y
        goal.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(self.yaw / 2.0)

        self.send_future = self.client.send_goal_async(goal)
        self.feedback_message = f"goal sent to ({self.x}, {self.y})"

    def update(self):
        if self.send_future is None:
            return py_trees.common.Status.FAILURE

        # Step 1: wait for the server to accept or reject the goal
        if self.goal_handle is None:
            if not self.send_future.done():
                return py_trees.common.Status.RUNNING
            self.goal_handle = self.send_future.result()
            if not self.goal_handle.accepted:
                self.feedback_message = "goal rejected"
                return py_trees.common.Status.FAILURE
            self.result_future = self.goal_handle.get_result_async()

        # Step 2: wait for the robot to arrive
        if not self.result_future.done():
            return py_trees.common.Status.RUNNING

        status = self.result_future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.feedback_message = "arrived"
            return py_trees.common.Status.SUCCESS

        self.feedback_message = f"navigation failed (status {status})"
        return py_trees.common.Status.FAILURE

    def terminate(self, new_status):
        """If interrupted while running, cancel the Nav2 goal."""
        if (
            self.status == py_trees.common.Status.RUNNING
            and self.goal_handle is not None
            and self.result_future is not None
            and not self.result_future.done()
        ):
            self.goal_handle.cancel_goal_async()
