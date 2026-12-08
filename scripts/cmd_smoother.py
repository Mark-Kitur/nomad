import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped


class CmdSmoother(Node):
    def __init__(self):
        super().__init__('cmd_smoother')

        self.sub = self.create_subscription(
            TwistStamped,
            '/teleop_cmd_vel',
            self.cmd_callback,
            10
        )

        self.pub = self.create_publisher(
            TwistStamped,
            '/four_wheels_robot/velocity_controller/cmd_vel',
            10
        )

        self.target_linear = 0.0
        self.target_angular = 0.0

        self.current_linear = 0.0
        self.current_angular = 0.0

        self.max_linear = 0.04
        self.max_angular = 0.10

        self.linear_step = 0.004
        self.angular_step = 0.01

        self.timer = self.create_timer(0.05, self.update)

    def cmd_callback(self, msg):
        self.target_linear = max(
            -self.max_linear,
            min(self.max_linear, msg.twist.linear.x)
        )

        self.target_angular = max(
            -self.max_angular,
            min(self.max_angular, msg.twist.angular.z)
        )

    def approach(self, current, target, step):
        if current < target:
            return min(current + step, target)
        if current > target:
            return max(current - step, target)
        return current

    def update(self):
        self.current_linear = self.approach(
            self.current_linear,
            self.target_linear,
            self.linear_step
        )

        self.current_angular = self.approach(
            self.current_angular,
            self.target_angular,
            self.angular_step
        )

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = self.current_linear
        msg.twist.angular.z = self.current_angular

        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CmdSmoother()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()