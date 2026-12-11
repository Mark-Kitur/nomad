#!/usr/bin/env python3

import math
import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from multi_robot_coordination.msg import CoordinationState
from multi_robot_coordination.srv import ReleaseArea
from tf2_ros import Buffer, TransformListener


def cross(a, b, p):
    return ((b[0] - a[0]) * (p[1] - a[1]) -
            (b[1] - a[1]) * (p[0] - a[0]))


class ClearanceMonitor(Node):

    def __init__(self):
        super().__init__('clearance_monitor')

        self.declare_parameter('robot_id', 'dojo_robot')
        self.declare_parameter('base_frame', 'dojo_robot/base_footprint')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('config_file', '')

        self.robot_id = self.get_parameter('robot_id').value
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value
        config_file = self.get_parameter('config_file').value

        if not config_file:
            raise RuntimeError('config_file parameter is required')

        with open(config_file, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f)

        coordination = config['coordination']
        self.footprint = coordination['footprint']
        self.padding = float(coordination['footprint_padding'])
        self.areas = config['areas']

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.state_sub = self.create_subscription(
            CoordinationState,
            '/coordination/robot_states',
            self.state_callback,
            qos)

        self.release_client = self.create_client(
            ReleaseArea, f'/{self.robot_id}/coordinator_node/release_area')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.last_state = None
        self.pending_release = None

        self.create_timer(0.1, self.check_clearance)

    def state_callback(self, msg):
        if msg.robot_id == self.robot_id:
            self.last_state = msg

    def get_footprint_world(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None

        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        cy = math.cos(yaw)
        sy = math.sin(yaw)

        # Expand each footprint vertex in four directions. This is a
        # conservative axis-aligned padding in the robot's local frame.
        expanded = []
        for x, y in self.footprint:
            for dx, dy in (
                    (self.padding, self.padding),
                    (self.padding, -self.padding),
                    (-self.padding, self.padding),
                    (-self.padding, -self.padding)):
                px = x + dx
                py = y + dy
                wx = t.x + px * cy - py * sy
                wy = t.y + px * sy + py * cy
                expanded.append((wx, wy))
        return expanded

    def wholly_on_side(self, polygon, line, positive):
        signs = [cross(line[0], line[1], p) for p in polygon]
        if positive:
            return all(s > 0.02 for s in signs)
        return all(s < -0.02 for s in signs)

    def check_clearance(self):
        state = self.last_state
        if state is None or not state.has_reservation:
            return

        area_id = state.reserved_area
        area = self.areas.get(area_id)
        if area is None:
            self.get_logger().error(f'Unknown reserved area: {area_id}')
            return

        polygon = self.get_footprint_world()
        if polygon is None:
            return

        if state.reservation_direction == CoordinationState.ENTERING:
            # Entering from south to north: clear only after the entire
            # padded footprint is north of the far/exit boundary.
            clear = self.wholly_on_side(
                polygon, area['exit_line'], positive=True)
        elif state.reservation_direction == CoordinationState.EXITING:
            # Exiting north to south: clear only after the entire
            # padded footprint is south of the entry boundary.
            clear = self.wholly_on_side(
                polygon, area['entry_line'], positive=False)
        else:
            return

        if not clear:
            self.pending_release = None
            return

        key = (
            state.reserved_area,
            state.request_id,
            state.reservation_epoch)

        if self.pending_release != key:
            self.pending_release = key

        if not self.release_client.service_is_ready():
            return

        request = ReleaseArea.Request()
        request.area_id = state.reserved_area
        request.request_id = state.request_id
        request.reservation_epoch = state.reservation_epoch
        request.footprint_clear = True

        future = self.release_client.call_async(request)
        future.add_done_callback(self.release_done)

    def release_done(self, future):
        try:
            result = future.result()
            if result.accepted:
                self.get_logger().info(result.message)
                self.pending_release = None
            else:
                self.get_logger().warning(result.message)
        except Exception as exc:
            self.get_logger().error(f'Release request failed: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = ClearanceMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()