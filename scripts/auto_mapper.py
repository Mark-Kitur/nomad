#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry


class AutoMapper(Node):
    def __init__(self):
        super().__init__('auto_mapper')

        self.cmd_pub = self.create_publisher(
            TwistStamped,
            '/velocity_controller/cmd_vel',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/velocity_controller/odom',
            self.odom_callback,
            10
        )

        self.x = None
        self.y = None
        self.yaw = None

        self.start_x = None
        self.start_y = None
        self.start_yaw = None

        self.waypoints = []
        self.current = 0
        self.ready = False
        self.finished = False

        self.timer = self.create_timer(0.05, self.control)

        self.get_logger().info('Waiting for odometry...')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.yaw = math.atan2(siny, cosy)

        if not self.ready:
            self.start_x = self.x
            self.start_y = self.y
            self.start_yaw = self.yaw

            # Relative mapping pattern.
            #
            # Start near one side of the field.
            # First go to the opposite side, then sweep back and forth.
            #
            # Coordinates are relative to where the robot actually started.
            self.waypoints = [
                (-3.6,  0.0),
                (-3.6,  0.45),
                ( 0.0,  0.45),
                ( 0.0,  0.90),
                (-3.6,  0.90),
                (-3.6,  1.35),
                ( 0.0,  1.35),
                ( 0.0,  0.90),
                (-3.6,  0.90),
                (-3.6,  0.45),
                ( 0.0,  0.45),
            ]

            self.ready = True

            self.get_logger().info(
                f'Start pose: x={self.start_x:.2f}, '
                f'y={self.start_y:.2f}'
            )
            self.get_logger().info('Autonomous mapping route starting...')

    def normalize(self, angle):
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def publish(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.cmd_pub.publish(msg)

    def control(self):
        if not self.ready or self.finished:
            if self.finished:
                self.publish(0.0, 0.0)
            return

        tx_rel, ty_rel = self.waypoints[self.current]

        tx = self.start_x + tx_rel
        ty = self.start_y + ty_rel

        dx = tx - self.x
        dy = ty - self.y

        distance = math.hypot(dx, dy)

        if distance < 0.10:
            self.get_logger().info(
                f'Waypoint {self.current + 1}/'
                f'{len(self.waypoints)} reached'
            )

            self.current += 1

            if self.current >= len(self.waypoints):
                self.finished = True
                self.publish(0.0, 0.0)
                self.get_logger().info(
                    'MAPPING COMPLETE — ROBOT STOPPED'
                )

            return

        target_yaw = math.atan2(dy, dx)
        yaw_error = self.normalize(target_yaw - self.yaw)

        # Turn in place if the heading is significantly wrong.
        if abs(yaw_error) > 0.30:
            angular = 0.20 if yaw_error > 0 else -0.20
            self.publish(0.0, angular)
            return

        # Slow forward motion.
        linear = 0.05

        # Gentle steering correction.
        angular = max(
            -0.12,
            min(0.12, 0.65 * yaw_error)
        )

        self.publish(linear, angular)


def main():
    rclpy.init()

    node = AutoMapper()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.publish(0.0, 0.0)
        time.sleep(0.3)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
