#!/usr/bin/env python3

import math
import time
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


def prepare_area(area_id, area):
    """
    Validate one entrance and work out which side of its line is "inside".

    Stores area['_inside_normal'], the unit vector across the line that
    points from the outside staging pose towards the inside one.
    """
    line = area.get('line')
    if not line or len(line) != 2:
        raise RuntimeError(
            f"{area_id}: 'line' must contain exactly two [x, y] points")

    a = (float(line[0][0]), float(line[0][1]))
    b = (float(line[1][0]), float(line[1][1]))
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    if length < 1e-6:
        raise RuntimeError(f'{area_id}: the two line points are identical')

    # Unit normal pointing to the left of a -> b.
    nx = -(b[1] - a[1]) / length
    ny = (b[0] - a[0]) / length

    def distance(pose):
        return (float(pose[0]) - a[0]) * nx + (float(pose[1]) - a[1]) * ny

    d_inside = distance(area['inside_staging_pose'])
    d_outside = distance(area['outside_staging_pose'])
    if d_inside * d_outside >= 0.0:
        raise RuntimeError(
            f'{area_id}: the inside and outside staging poses must be on '
            f'opposite sides of the line')

    sign = 1.0 if d_inside > 0.0 else -1.0
    area['line'] = [a, b]
    area['_inside_normal'] = (sign * nx, sign * ny)


def inside_distance(area, point):
    """Signed distance (m) from the line: positive on the inside side."""
    a = area['line'][0]
    n = area['_inside_normal']
    return (point[0] - a[0]) * n[0] + (point[1] - a[1]) * n[1]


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
        for area_id, area in self.areas.items():
            prepare_area(area_id, area)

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
        self.release_in_flight = False
        self.release_sent_at = 0.0
        self.released_key = None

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

    def wholly_on_side(self, polygon, area, inside):
        """True when the whole padded footprint is on one side of the line."""
        distances = [inside_distance(area, p) for p in polygon]
        if inside:
            return all(d > 0.02 for d in distances)
        return all(d < -0.02 for d in distances)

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
            # Entering: clear only after the entire padded footprint is on
            # the inside side of the line.
            clear = self.wholly_on_side(polygon, area, inside=True)
        elif state.reservation_direction == CoordinationState.EXITING:
            # Leaving: clear only after the entire padded footprint is on
            # the outside side of the line.
            clear = self.wholly_on_side(polygon, area, inside=False)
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

        # Already released (the state we hold may be a moment out of date),
        # or a release call is still on its way: do not send another.
        if key == self.released_key:
            return
        if (self.release_in_flight
                and time.monotonic() - self.release_sent_at < 3.0):
            return

        if not self.release_client.service_is_ready():
            return

        request = ReleaseArea.Request()
        request.area_id = state.reserved_area
        request.request_id = state.request_id
        request.reservation_epoch = state.reservation_epoch
        request.footprint_clear = True

        self.release_in_flight = True
        self.release_sent_at = time.monotonic()
        future = self.release_client.call_async(request)
        future.add_done_callback(
            lambda f, k=key: self.release_done(f, k))

    def release_done(self, future, key=None):
        self.release_in_flight = False
        try:
            result = future.result()
            if result.accepted:
                self.get_logger().info(result.message)
                self.pending_release = None
                self.released_key = key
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