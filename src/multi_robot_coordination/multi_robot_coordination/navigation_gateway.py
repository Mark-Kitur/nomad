#!/usr/bin/env python3

import math
import threading
import time
from typing import Optional

import yaml
import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose, ComputePathToPose

from multi_robot_coordination.msg import CoordinationState
from multi_robot_coordination.srv import (
    NavigateGoal, RequestArea, ReleaseArea)

from tf2_ros import Buffer, TransformListener


def quaternion_from_yaw(yaw):
    from geometry_msgs.msg import Quaternion

    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def signed_side(line_start, line_end, point):
    """Signed distance numerator from a directed line to a point."""
    return (
        (line_end[0] - line_start[0]) *
        (point[1] - line_start[1])
        -
        (line_end[1] - line_start[1]) *
        (point[0] - line_start[0])
    )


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


def segment_crossing_fraction(a, b, c, d, epsilon=1e-8):
    """
    Return the path-segment fraction where AB crosses CD.
    Return None when there is no proper intersection.
    """
    rx = b[0] - a[0]
    ry = b[1] - a[1]
    sx = d[0] - c[0]
    sy = d[1] - c[1]

    denominator = rx * sy - ry * sx

    if abs(denominator) < epsilon:
        return None

    qpx = c[0] - a[0]
    qpy = c[1] - a[1]

    t = (qpx * sy - qpy * sx) / denominator
    u = (qpx * ry - qpy * rx) / denominator

    # Ignore an intersection at the very beginning of the path.
    if epsilon < t <= 1.0 and 0.0 <= u <= 1.0:
        return t

    return None


class NavigationGateway(Node):

    def __init__(self):
        super().__init__('navigation_gateway')

        self.declare_parameter('robot_id', 'dojo_robot')
        self.declare_parameter('config_file', '')
        self.declare_parameter(
            'base_frame', 'dojo_robot/base_footprint')
        self.declare_parameter('map_frame', 'map')

        self.declare_parameter(
            'navigate_to_pose_action',
            '/dojo_robot/navigate_to_pose')
        self.declare_parameter(
            'compute_path_to_pose_action',
            '/dojo_robot/compute_path_to_pose')

        self.declare_parameter('action_server_timeout_sec', 10.0)
        self.declare_parameter('action_result_timeout_sec', 1800.0)
        self.declare_parameter('reservation_timeout_sec', 30.0)
        self.declare_parameter('clearance_timeout_sec', 120.0)
        self.declare_parameter('maximum_entrance_crossings', 20)

        # How long a robot keeps WAITING (at its staging pose) for an
        # entrance: another robot holds it, a competing request is being
        # arbitrated, or peer communication is down. Must be longer than
        # the coordinator's dead-peer timeouts (auto_clear_silence_sec +
        # auto_clear_tf_frozen_sec, 30 s by default) or a dead peer could
        # never be given up on. After it expires the mission fails.
        self.declare_parameter('entrance_wait_timeout_sec', 180.0)
        self.declare_parameter('entrance_retry_interval_sec', 1.0)

        self.robot_id = self.get_parameter('robot_id').value
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        self.action_server_timeout = float(
            self.get_parameter('action_server_timeout_sec').value)
        self.action_result_timeout = float(
            self.get_parameter('action_result_timeout_sec').value)
        self.reservation_timeout = float(
            self.get_parameter('reservation_timeout_sec').value)
        self.clearance_timeout = float(
            self.get_parameter('clearance_timeout_sec').value)
        self.maximum_crossings = int(
            self.get_parameter('maximum_entrance_crossings').value)
        self.entrance_wait_timeout = float(
            self.get_parameter('entrance_wait_timeout_sec').value)
        self.entrance_retry_interval = float(
            self.get_parameter('entrance_retry_interval_sec').value)

        config_file = self.get_parameter('config_file').value
        if not config_file:
            raise RuntimeError(
                'The config_file parameter must point to shared_areas.yaml')

        with open(config_file, 'r', encoding='utf-8') as stream:
            config = yaml.safe_load(stream)

        self.areas = config['areas']
        for area_id, area in self.areas.items():
            prepare_area(area_id, area)
        self.footprint = config['coordination']['footprint']
        self.padding = float(config['coordination']['footprint_padding'])

        self.service_group = ReentrantCallbackGroup()
        self.action_group = ReentrantCallbackGroup()
        self.subscription_group = ReentrantCallbackGroup()

        qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE)

        self.state_sub = self.create_subscription(
            CoordinationState,
            '/coordination/robot_states',
            self.state_callback,
            qos,
            callback_group=self.subscription_group)

        self.request_client = self.create_client(
            RequestArea,
            f'/{self.robot_id}/coordinator_node/request_area',
            callback_group=self.action_group)

        self.release_client = self.create_client(
            ReleaseArea,
            f'/{self.robot_id}/coordinator_node/release_area',
            callback_group=self.action_group)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        nav_action_name = self.get_parameter(
            'navigate_to_pose_action').value
        path_action_name = self.get_parameter(
            'compute_path_to_pose_action').value

        self.navigate_client = ActionClient(
            self,
            NavigateToPose,
            nav_action_name,
            callback_group=self.action_group)

        self.path_client = ActionClient(
            self,
            ComputePathToPose,
            path_action_name,
            callback_group=self.action_group)

        self.navigate_service = self.create_service(
            NavigateGoal,
            '~/navigate',
            self.navigate_callback,
            callback_group=self.service_group)

        self.state_condition = threading.Condition()
        self.own_state: Optional[CoordinationState] = None

        self.navigation_lock = threading.Lock()
        self.get_logger().info(
            f'Navigation gateway ready for {self.robot_id}')

    # ---------------------------------------------------------
    # Coordination state
    # ---------------------------------------------------------

    def state_callback(self, msg):
        if msg.robot_id != self.robot_id:
            return

        with self.state_condition:
            self.own_state = msg
            self.state_condition.notify_all()

    def get_own_state(self):
        with self.state_condition:
            return self.own_state

    def wait_for_local_state(self, timeout=5.0):
        deadline = time.monotonic() + timeout

        with self.state_condition:
            while self.own_state is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise RuntimeError(
                        'No coordination state received from local coordinator')
                self.state_condition.wait(timeout=remaining)

            return self.own_state

    # ---------------------------------------------------------
    # Pose helpers
    # ---------------------------------------------------------

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = self.map_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = 0.0
        pose.pose.orientation = quaternion_from_yaw(float(yaw))
        return pose

    def normalize_pose(self, pose):
        result = PoseStamped()
        result.header = pose.header
        result.pose = pose.pose

        if not result.header.frame_id:
            result.header.frame_id = self.map_frame

        if result.header.frame_id != self.map_frame:
            raise RuntimeError(
                f'Pose frame {result.header.frame_id} is not {self.map_frame}; '
                'transform the pose before submitting it')

        result.header.stamp = self.get_clock().now().to_msg()
        return result

    @staticmethod
    def xy(pose):
        return (
            pose.pose.position.x,
            pose.pose.position.y,
        )

    # ---------------------------------------------------------
    # Asynchronous Nav2 action helpers
    # ---------------------------------------------------------

    def wait_for_action_server(self, client, label):
        if not client.wait_for_server(
                timeout_sec=self.action_server_timeout):
            raise RuntimeError(f'{label} action server is unavailable')

    def compute_path(self, goal):
        self.wait_for_action_server(
            self.path_client, 'ComputePathToPose')

        action_goal = ComputePathToPose.Goal()
        action_goal.goal = goal
        action_goal.use_start = False

        goal_event = threading.Event()
        goal_result = {'handle': None, 'error': None}

        def goal_response(future):
            try:
                goal_result['handle'] = future.result()
            except Exception as exc:
                goal_result['error'] = exc
            finally:
                goal_event.set()

        self.path_client.send_goal_async(
            action_goal).add_done_callback(goal_response)

        if not goal_event.wait(self.action_result_timeout):
            raise RuntimeError('Timed out waiting for path goal response')

        if goal_result['error']:
            raise RuntimeError(
                f'Path goal response failed: {goal_result["error"]}')

        handle = goal_result['handle']
        if handle is None or not handle.accepted:
            raise RuntimeError('ComputePathToPose goal was rejected')

        result_event = threading.Event()
        result_data = {'result': None, 'error': None}

        def path_result(future):
            try:
                result_data['result'] = future.result()
            except Exception as exc:
                result_data['error'] = exc
            finally:
                result_event.set()

        handle.get_result_async().add_done_callback(path_result)

        if not result_event.wait(self.action_result_timeout):
            handle.cancel_goal_async()
            raise RuntimeError('Timed out waiting for computed path')

        if result_data['error']:
            raise RuntimeError(
                f'Path result failed: {result_data["error"]}')

        wrapped = result_data['result']
        if wrapped is None:
            raise RuntimeError('ComputePathToPose returned no result')

        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f'Path planning failed with status {wrapped.status}')

        path = wrapped.result.path
        if len(path.poses) < 2:
            raise RuntimeError('Planner returned an empty or incomplete path')

        return path

    def navigate_to_pose(self, goal):
        self.wait_for_action_server(
            self.navigate_client, 'NavigateToPose')

        action_goal = NavigateToPose.Goal()
        action_goal.pose = goal

        goal_event = threading.Event()
        goal_data = {'handle': None, 'error': None}

        def goal_response(future):
            try:
                goal_data['handle'] = future.result()
            except Exception as exc:
                goal_data['error'] = exc
            finally:
                goal_event.set()

        self.navigate_client.send_goal_async(
            action_goal).add_done_callback(goal_response)

        if not goal_event.wait(self.action_result_timeout):
            raise RuntimeError('Timed out waiting for navigation goal response')

        if goal_data['error']:
            raise RuntimeError(
                f'Navigation goal response failed: {goal_data["error"]}')

        handle = goal_data['handle']
        if handle is None or not handle.accepted:
            raise RuntimeError('Nav2 rejected the navigation goal')

        result_event = threading.Event()
        result_data = {'result': None, 'error': None}

        def navigation_result(future):
            try:
                result_data['result'] = future.result()
            except Exception as exc:
                result_data['error'] = exc
            finally:
                result_event.set()

        handle.get_result_async().add_done_callback(navigation_result)

        if not result_event.wait(self.action_result_timeout):
            cancel_future = handle.cancel_goal_async()
            cancel_event = threading.Event()
            cancel_future.add_done_callback(
                lambda _: cancel_event.set())
            cancel_event.wait(5.0)
            raise RuntimeError(
                'Navigation timed out; cancellation was requested')

        if result_data['error']:
            raise RuntimeError(
                f'Navigation result failed: {result_data["error"]}')

        wrapped = result_data['result']
        if wrapped is None:
            raise RuntimeError('Nav2 returned no navigation result')

        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f'Navigation failed with action status {wrapped.status}')

    # ---------------------------------------------------------
    # Entrance detection
    # ---------------------------------------------------------

    def find_crossings(self, path):
        """
        Every entrance crossing along the path, in route order, as
        (arc_length_m, area_id, direction).

        An entrance is one line. Crossing it from the outside side to the
        inside side is ENTERING; crossing back is EXITING.
        """
        candidates = []
        poses = path.poses

        # Route length up to the start of each segment.
        cumulative = [0.0]
        for index in range(len(poses) - 1):
            a = self.xy(poses[index])
            b = self.xy(poses[index + 1])
            cumulative.append(
                cumulative[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))

        for area_id, area in self.areas.items():
            c, d = area['line']

            for index in range(len(poses) - 1):
                a = self.xy(poses[index])
                b = self.xy(poses[index + 1])

                fraction = segment_crossing_fraction(a, b, c, d)
                if fraction is None:
                    continue

                side_a = inside_distance(area, a)
                side_b = inside_distance(area, b)

                if side_a < 0.0 and side_b > 0.0:
                    direction = RequestArea.Request.ENTERING
                elif side_a > 0.0 and side_b < 0.0:
                    direction = RequestArea.Request.EXITING
                else:
                    continue

                segment_length = math.hypot(b[0] - a[0], b[1] - a[1])
                candidates.append((
                    cumulative[index] + fraction * segment_length,
                    area_id,
                    direction,
                ))

        candidates.sort(key=lambda item: item[0])

        # A jittery path can cross the same line twice in a row.
        crossings = []
        for arc, area_id, direction in candidates:
            if (crossings and crossings[-1][1] == area_id
                    and crossings[-1][2] == direction
                    and arc - crossings[-1][0] < 0.3):
                continue
            crossings.append((arc, area_id, direction))
        return crossings

    def find_first_crossing(self, path):
        crossings = self.find_crossings(path)
        if not crossings:
            return None
        _, area_id, direction = crossings[0]
        return area_id, direction

    # ---------------------------------------------------------
    # Reservation protocol
    # ---------------------------------------------------------

    def pause(self, seconds):
        with self.state_condition:
            self.state_condition.wait(timeout=seconds)

    def call_service(self, client, request, label, timeout=5.0):
        event = threading.Event()
        result_data = {'response': None, 'error': None}

        def service_response(future):
            try:
                result_data['response'] = future.result()
            except Exception as exc:
                result_data['error'] = exc
            finally:
                event.set()

        client.call_async(request).add_done_callback(service_response)

        if not event.wait(timeout):
            raise RuntimeError(f'{label} service timed out')
        if result_data['error']:
            raise RuntimeError(
                f'{label} service failed: {result_data["error"]}')
        if result_data['response'] is None:
            raise RuntimeError(f'{label} returned no response')
        return result_data['response']

    def request_reservation(self, area_id, direction,
                            return_none_if_lost=False):
        """
        Return (request_id, epoch) once this robot owns the entrance.

        The first request is made at planning time, before the robot moves,
        from its current position (the priority distance is the distance
        from there to its staging pose; the closer robot wins).

        With return_none_if_lost=True, losing the contest (the peer holds
        the entrance or won it) makes this return None straight away, so
        the caller can drive to the staging pose and wait there. Problems
        that are not a lost contest (communication down, service missing)
        still make the robot hold where it is.

        Otherwise the robot WAITS where it is instead of failing when the
        entrance is not available yet:
          * the peer holds the entrance or won the priority contest;
          * peer communication is down (the coordinator fails closed and
            reports it; the robot holds position until it is confirmed
            again, or until the coordinator enters SOLO mode because the
            peer is dead);
          * the request was denied or timed out (it is simply retried).
        Only after entrance_wait_timeout_sec does the mission fail.
        """
        deadline = time.monotonic() + self.entrance_wait_timeout
        interval = self.entrance_retry_interval
        reason = 'no attempt made'
        last_log = -1e9

        def waiting(text):
            nonlocal reason, last_log
            reason = text
            now = time.monotonic()
            if now - last_log >= 10.0:
                last_log = now
                self.get_logger().info(f'{area_id}: waiting - {text}')

        while time.monotonic() < deadline:
            if not self.request_client.wait_for_service(timeout_sec=1.0):
                waiting('RequestArea service is unavailable')
                self.pause(interval)
                continue

            state = self.wait_for_local_state()

            if state.availability_status not in (
                    CoordinationState.ACTIVE, CoordinationState.SOLO):
                waiting('peer communication is not confirmed; '
                        'holding position')
                self.pause(interval)
                continue

            if not math.isfinite(state.x) or not math.isfinite(state.y):
                waiting('no valid robot position yet')
                self.pause(interval)
                continue

            area = self.areas[area_id]
            staging = (area['outside_staging_pose']
                       if direction == RequestArea.Request.ENTERING
                       else area['inside_staging_pose'])

            request = RequestArea.Request()
            request.area_id = area_id
            request.direction = direction
            request.priority_distance = math.hypot(
                state.x - float(staging[0]), state.y - float(staging[1]))

            try:
                response = self.call_service(
                    self.request_client, request, 'RequestArea')
            except RuntimeError as exc:
                waiting(str(exc))
                self.pause(interval)
                continue

            if response.request_id == 0:
                # 'INVALID:' can never succeed; everything else is BUSY.
                if response.message.startswith('INVALID'):
                    raise RuntimeError(response.message)
                if return_none_if_lost and not any(
                        word in response.message
                        for word in ('communication', 'another',
                                     'handshake')):
                    self.get_logger().info(
                        f'{area_id}: entrance is taken by the peer '
                        f'({response.message})')
                    return None
                waiting(response.message or 'request rejected')
                self.pause(interval)
                continue

            if response.message.startswith('DEGRADED'):
                self.get_logger().warning(f'{area_id}: {response.message}')

            outcome, why = self.wait_for_outcome(
                area_id, response.request_id, response.reservation_epoch)

            if outcome == 'granted':
                return response.request_id, response.reservation_epoch

            if outcome == 'ended' and return_none_if_lost:
                self.get_logger().info(
                    f'{area_id}: lost the entrance to the peer')
                return None

            waiting(why)
            if outcome != 'ended':
                # Best effort. The coordinator refuses mid-handshake; the
                # next loop then simply waits for the same request again.
                self.abort_request(
                    area_id, response.request_id,
                    response.reservation_epoch)
            self.pause(interval)

        raise RuntimeError(
            f'Entrance {area_id} was not available for '
            f'{self.entrance_wait_timeout:.0f} s ({reason}); '
            f'mission failed')

    def wait_for_outcome(self, area_id, request_id, epoch):
        """('granted'|'ended'|'comms'|'timeout', reason)."""
        deadline = time.monotonic() + self.reservation_timeout

        with self.state_condition:
            while time.monotonic() < deadline:
                state = self.own_state

                if state is not None:
                    if (state.has_reservation
                            and state.reserved_area == area_id
                            and state.request_id == request_id
                            and state.reservation_epoch == epoch):
                        return 'granted', ''

                    if state.ended_request_id >= request_id:
                        return 'ended', (
                            'request denied or yielded to the peer; '
                            'will retry')

                    if state.availability_status not in (
                            CoordinationState.ACTIVE,
                            CoordinationState.SOLO):
                        return 'comms', (
                            'peer communication lost during handshake')

                remaining = deadline - time.monotonic()
                self.state_condition.wait(timeout=min(0.2, remaining))

        return 'timeout', 'reservation not completed in time'

    def abort_request(self, area_id, request_id, epoch,
                      footprint_clear=False):
        if not self.release_client.service_is_ready():
            return False

        request = ReleaseArea.Request()
        request.area_id = area_id
        request.request_id = request_id
        request.reservation_epoch = epoch
        request.footprint_clear = footprint_clear
        request.abort = True

        try:
            response = self.call_service(
                self.release_client, request, 'ReleaseArea')
        except RuntimeError as exc:
            self.get_logger().warning(f'Abort failed: {exc}')
            return False

        self.get_logger().info(f'{area_id}: abort -> {response.message}')
        return bool(response.accepted)

    # ---------------------------------------------------------
    # Cleanup after a failed crossing
    # ---------------------------------------------------------

    def footprint_points(self):
        """Padded footprint corners in the map frame, or None (no TF)."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:
            return None

        q = t.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cy, sy = math.cos(yaw), math.sin(yaw)

        points = []
        for x, y in self.footprint:
            for dx, dy in ((self.padding, self.padding),
                           (self.padding, -self.padding),
                           (-self.padding, self.padding),
                           (-self.padding, -self.padding)):
                px, py = x + dx, y + dy
                points.append((
                    t.transform.translation.x + px * cy - py * sy,
                    t.transform.translation.y + px * sy + py * cy))
        return points

    def footprint_clearance(self, area_id, direction):
        """
        How far the nearest footprint corner still is from being past the
        line, towards the side the robot is heading for. Positive means the
        footprint is fully beyond the line by that many metres; zero or
        negative means part of the robot is still over or before the line.
        None when the robot pose is unknown.
        """
        points = self.footprint_points()
        if points is None:
            return None
        area = self.areas[area_id]
        sign = 1.0 if direction == RequestArea.Request.ENTERING else -1.0
        return min(sign * inside_distance(area, p) for p in points)

    def clear_distance(self):
        """Distance a goal must be beyond the line for the robot to clear it."""
        radius = max(math.hypot(abs(float(x)) + self.padding,
                                abs(float(y)) + self.padding)
                     for x, y in self.footprint)
        return radius + 0.05

    def footprint_on_origin_side(self, area_id, direction):
        """
        True only when the whole padded footprint is still on the side of
        the line the robot started from (outside when entering, inside
        when leaving), i.e. clear of the doorway.
        """
        points = self.footprint_points()
        if points is None:
            return False

        area = self.areas[area_id]
        if direction == RequestArea.Request.ENTERING:
            return all(inside_distance(area, p) < -0.02 for p in points)
        return all(inside_distance(area, p) > 0.02 for p in points)

    def cleanup_after_failure(self, area_id, direction):
        """
        A failed mission must not leave an entrance locked for the peer.
        A pending request is aborted. A reservation is released only if the
        robot is verifiably still clear of the doorway; otherwise it is
        kept (the robot may be inside) and the clearance monitor releases
        it once the footprint is clear.
        """
        try:
            state = self.get_own_state()
            if state is None:
                return

            if (state.requested_area == area_id
                    and state.requested_request_id):
                self.abort_request(
                    area_id, state.requested_request_id,
                    state.requested_epoch)

            if state.has_reservation and state.reserved_area == area_id:
                if self.footprint_on_origin_side(area_id, direction):
                    self.abort_request(
                        area_id, state.request_id,
                        state.reservation_epoch, footprint_clear=True)
                else:
                    self.get_logger().error(
                        f'{area_id}: mission failed with the robot in or '
                        f'beyond the doorway; reservation kept until the '
                        f'footprint is clear')
        except Exception as exc:
            self.get_logger().error(f'Cleanup after failure: {exc}')

    def wait_for_reservation_release(
            self, area_id, request_id, epoch, direction=None):
        deadline = time.monotonic() + self.clearance_timeout
        last_log = time.monotonic()

        with self.state_condition:
            while time.monotonic() < deadline:
                state = self.own_state

                if state is not None:
                    # Still holding this exact reservation.
                    if (
                        state.has_reservation
                        and state.reserved_area == area_id
                        and state.request_id == request_id
                        and state.reservation_epoch == epoch
                    ):
                        pass

                    # The coordinator reports that the reservation has ended.
                    elif (
                        not state.has_reservation
                        and state.reserved_area == ''
                    ):
                        return

                    # A different reservation appearing unexpectedly is unsafe.
                    elif (
                        state.reserved_area != area_id
                        or state.request_id != request_id
                        or state.reservation_epoch != epoch
                    ):
                        raise RuntimeError(
                            'Reservation state changed unexpectedly')

                if direction is not None and (
                        time.monotonic() - last_log >= 10.0):
                    last_log = time.monotonic()
                    gap = self.footprint_clearance(area_id, direction)
                    if gap is None:
                        why = 'the robot position (TF) is not available'
                    else:
                        why = (f'the robot footprint is {gap:+.2f} m '
                               f'beyond the line (it must be beyond 0.02 m)')
                    self.get_logger().warning(
                        f'{area_id}: waiting for the entrance to be '
                        f'released; {why}')

                remaining = deadline - time.monotonic()
                self.state_condition.wait(timeout=min(0.2, remaining))

        raise RuntimeError(
            'Timed out waiting for footprint-clearance release; '
            'the gateway will not continue through another entrance')

    # ---------------------------------------------------------
    # Entrance traversal
    # ---------------------------------------------------------

    def pose_beyond_crossing(self, path, arc, area_id, direction,
                             distance=0.5):
        """
        A pose on the planned path just past the line (at least `distance`
        metres beyond it, so the footprint is clear), heading along the
        path. None if the path never gets that far.
        """
        area = self.areas[area_id]
        sign = 1.0 if direction == RequestArea.Request.ENTERING else -1.0
        poses = path.poses
        travelled = 0.0

        for index in range(1, len(poses)):
            a = self.xy(poses[index - 1])
            b = self.xy(poses[index])
            travelled += math.hypot(b[0] - a[0], b[1] - a[1])
            if travelled <= arc:
                continue
            if sign * inside_distance(area, b) >= distance:
                heading = math.atan2(b[1] - a[1], b[0] - a[0])
                return self.make_pose(b[0], b[1], heading)
        return None

    def coordinate_entrance(self, area_id, direction, goal=None,
                            path=None, arc=0.0, crossing_count=1):
        """
        Get the entrance, then go through it.

        The request is made straight away (before moving). The winner just
        drives on; it never stops at a staging pose. The loser drives to its
        staging pose and asks again there: if the entrance is free by then
        it goes on at once, otherwise it waits at the staging pose.

        Returns True when the robot was driven all the way to the goal and
        False when it only went through the entrance (the caller re-plans).
        """
        area = self.areas[area_id]

        # The staging pose is where a robot waits when the entrance is held
        # by the other robot: outside when entering, inside when leaving.
        nx, ny = area['_inside_normal']
        if direction == RequestArea.Request.ENTERING:
            staging_xy = area['outside_staging_pose']
            far_xy = area['inside_staging_pose']
            heading = math.atan2(ny, nx)
        elif direction == RequestArea.Request.EXITING:
            staging_xy = area['inside_staging_pose']
            far_xy = area['outside_staging_pose']
            heading = math.atan2(-ny, -nx)
        else:
            raise RuntimeError('Unknown entrance direction')

        staging_pose = (float(staging_xy[0]), float(staging_xy[1]), heading)

        # A goal too close to the line can never be released: the robot
        # parked there would still be over the line. Refuse it up front,
        # before taking the entrance.
        if path is not None and crossing_count == 1 and goal is not None:
            sign = 1.0 if direction == RequestArea.Request.ENTERING else -1.0
            gx, gy = self.xy(goal)
            beyond = sign * inside_distance(area, (gx, gy))
            needed = self.clear_distance()
            if beyond < needed:
                raise RuntimeError(
                    f'The goal is only {beyond:.2f} m beyond the '
                    f'{area_id} line; it must be at least {needed:.2f} m '
                    f'beyond it so the robot is clear of the entrance')

        try:
            # Decide first, before moving: the route crosses this entrance,
            # so ask for it now, from the current position.
            granted = self.request_reservation(
                area_id, direction, return_none_if_lost=True)

            if granted is None:
                # Lost: go to the staging pose and ask again there.
                self.get_logger().info(
                    f'{area_id}: entrance is busy; going to the staging '
                    f'pose to wait')
                self.navigate_to_pose(self.make_pose(*staging_pose))
                granted = self.request_reservation(area_id, direction)

                if path is not None:
                    # Plan again from the staging pose.
                    path = self.compute_path(goal)
                    crossings = self.find_crossings(path)
                    if (not crossings
                            or crossings[0][1:] != (area_id, direction)):
                        # The route no longer needs this entrance.
                        self.cleanup_after_failure(area_id, direction)
                        return False
                    arc = crossings[0][0]
                    crossing_count = len(crossings)

            request_id, epoch = granted
            self.get_logger().info(
                f'{area_id}: reservation confirmed; going through')

            if path is None:
                # Explicit entrance request without a planned path.
                target = self.make_pose(
                    float(far_xy[0]), float(far_xy[1]), heading)
                reached_goal = False
            elif crossing_count == 1:
                # Only this entrance on the way: go straight to the goal.
                target = goal
                reached_goal = True
            else:
                # More entrances later: go just past this line, then plan
                # again so the next entrance is handled from there.
                target = self.pose_beyond_crossing(
                    path, arc, area_id, direction)
                reached_goal = target is None
                if target is None:
                    target = goal

            # If the doorway is blocked (for example by a dead robot)
            # Nav2 fails here and the mission is reported as failed.
            try:
                self.navigate_to_pose(target)
            except RuntimeError as exc:
                raise RuntimeError(
                    f'{area_id}: could not cross the entrance; the '
                    f'doorway may be blocked ({exc})') from exc

            # The clearance monitor releases the entrance once the whole
            # padded footprint is on the far side of the line.
            self.wait_for_reservation_release(
                area_id, request_id, epoch, direction)
        except Exception:
            self.cleanup_after_failure(area_id, direction)
            raise

        self.get_logger().info(
            f'{area_id}: footprint clear and reservation released')
        return reached_goal

    # ---------------------------------------------------------
    # Route execution
    # ---------------------------------------------------------

    def execute_waypoint(self, original_goal, explicit_area=''):
        goal = self.normalize_pose(original_goal)
        crossings_done = 0

        while True:
            path = self.compute_path(goal)

            arc = 0.0
            count = 1
            if explicit_area:
                crossing = self.infer_explicit_direction(
                    explicit_area, goal)
                explicit = True
                explicit_area = ''
            else:
                explicit = False
                found = self.find_crossings(path)
                if found:
                    arc = found[0][0]
                    count = len(found)
                    crossing = (found[0][1], found[0][2])
                else:
                    crossing = None

            if crossing is None:
                self.navigate_to_pose(goal)
                return

            area_id, direction = crossing

            crossings_done += 1
            if crossings_done > self.maximum_crossings:
                raise RuntimeError(
                    'Maximum entrance crossing count exceeded; '
                    'check the map and entrance geometry')

            self.get_logger().info(
                f'Route requires {direction} crossing at {area_id}')

            reached_goal = self.coordinate_entrance(
                area_id, direction, goal=goal,
                path=None if explicit else path,
                arc=arc, crossing_count=count)
            if reached_goal:
                return
            # Otherwise plan again from the robot's new location. The
            # original destination remains unchanged.

    def infer_explicit_direction(self, area_id, goal):
        if area_id not in self.areas:
            raise RuntimeError(f'Unknown area ID: {area_id}')

        area = self.areas[area_id]
        gx, gy = self.xy(goal)

        inside = area['inside_staging_pose']
        outside = area['outside_staging_pose']

        distance_inside = math.hypot(
            gx - float(inside[0]), gy - float(inside[1]))
        distance_outside = math.hypot(
            gx - float(outside[0]), gy - float(outside[1]))

        if abs(distance_inside - distance_outside) < 1e-6:
            raise RuntimeError(
                'Cannot infer entrance direction from an ambiguous goal')

        return (
            area_id,
            RequestArea.Request.ENTERING
            if distance_inside < distance_outside
            else RequestArea.Request.EXITING,
        )

    # ---------------------------------------------------------
    # NavigateGoal service
    # ---------------------------------------------------------

    def navigate_callback(self, request, response):
        if not self.navigation_lock.acquire(blocking=False):
            response.accepted = False
            response.message = (
                'This gateway is already executing another navigation request')
            return response

        try:
            if request.navigation_type == NavigateGoal.Request.NAVIGATE_TO_POSE:
                goal = self.normalize_pose(request.goal_pose)

                self.execute_waypoint(goal, explicit_area=request.area_id)

            elif request.navigation_type == NavigateGoal.Request.NAVIGATE_THROUGH_POSES:
                if not request.poses:
                    raise RuntimeError(
                        'NavigateThroughPoses request contains no poses')

                # Preserve the supplied waypoint order. Each leg is planned
                # separately so entrances are handled before proceeding.
                for index, waypoint in enumerate(request.poses):
                    self.get_logger().info(
                        f'Processing waypoint {index + 1}/{len(request.poses)}')
                    self.execute_waypoint(waypoint)

            else:
                raise RuntimeError('Unsupported navigation_type value')

            response.accepted = True
            response.message = 'Navigation request completed successfully'

        except Exception as exc:
            response.accepted = False
            response.message = str(exc)
            self.get_logger().error(
                f'Navigation request stopped: {response.message}')

        finally:
            self.navigation_lock.release()

        return response


def main(args=None):
    rclpy.init(args=args)

    node = NavigationGateway()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()