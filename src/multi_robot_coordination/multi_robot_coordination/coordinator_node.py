#!/usr/bin/env python3
"""
Decentralised entrance coordinator (one instance per robot).

Protocol (peer to peer, topic /coordination/requests):

    requester                         responder
    REQUEST  ------------------------>
             <------------------------ ACK      (responder creates a hold)
    GRANT    ------------------------>          (responder records the grant)
             <------------------------ CONFIRM
    (requester now owns the reservation)
    RELEASE  ------------------------>          (after the footprint is clear)

Agreement on the winner
-----------------------
Both robots rank competing requests with the SAME deterministic key:

    (quantised distance, request time, robot id)      smaller wins

so both reach the same winner without negotiating.  The reservation is only
valid once the REQUEST/ACK/GRANT/CONFIRM handshake has completed.

Locking
-------
Locks are PER ENTRANCE.  Requests for the same entrance are arbitrated
with the priority key above; requests for different entrances do not
interact, so both robots can hold different entrances at the same time.
Each robot negotiates one request at a time (its gateway runs one mission),
so a robot never owns more than one reservation, and the heartbeat only
needs to describe one pending request and one entrance held for the peer.

Route plans (agreed before the journey starts)
----------------------------------------------
Before it moves, the gateway declares every shared entrance its route will
use, in order, each with the route distance to it (service ~/declare_plan).
The plan rides in the heartbeat.  For a door that BOTH robots plan to use,
both sides rank the claims with the same key

    (quantised route distance, plan time, robot id)      smaller goes first

computed from the two frozen plans, so the passage order is settled at
planning time and never flips as the robots move.  The robot that goes
second is told BUSY (ORDER) until the first has passed the door (the door
leaves the first robot's plan) or its plan is withdrawn.  Ranking by ROUTE
distance cannot create a circular wait between two robots, even when they
take the same doors in opposite order.

The plan only ever DELAYS a request.  Mutual exclusion is still guaranteed
by the REQUEST/ACK/GRANT/CONFIRM handshake at the door, which is taken only
when the robot is there.  A door that is missing from either plan falls
back to the runtime priority contest.  A silent peer's plan is ignored once
SOLO mode starts.

Failure handling
----------------
Heartbeat states carry enough information (requested_*, reserved_*,
peer_reserved_*) for each robot to detect stale holds and stale grants
(for example a lost RELEASE) and clear them.  If the peer is silent the node
fails closed and keeps every reservation.

Dead peer
---------
A silent peer would otherwise block the survivor forever, because the
survivor fails closed and a dead robot never releases its grant.  Two
guarded ways out exist, both ending in SOLO mode (the survivor reserves
without a peer handshake until the peer is heard again):

  1. Operator override  (service ~/peer_override, enable=true).
     Refused unless the operator confirms the peer is physically clear AND
     the peer has been silent for operator_min_silence_sec.

  2. Automatic, only when BOTH hold: the peer has been silent for
     auto_clear_silence_sec and its TF has been frozen for
     auto_clear_tf_frozen_sec (a dead robot stops publishing TF).
     If the peer's last known pose is outside the doorway zone (plus
     margin) of the requested entrance, its reservation is simply cleared.
     If it is INSIDE the zone it may be physically blocking the doorway:
     with allow_maneuver_around_dead_peer (default true) the survivor is
     still granted the entrance, flagged DEGRADED, and Nav2 obstacle
     avoidance decides whether it can get past.  If the way is blocked the
     navigation fails and the mission is reported as failed.  With the
     parameter false the entrance stays BUSY until an operator override.

Clearing is revocable: if the peer comes back and reports a reservation this
robot had cleared, the reservation is adopted again.  Stale ACK holds of a
silent peer are dropped (a dropped hold cannot be turned into a
reservation), and a request stuck waiting for CONFIRM from a silent peer is
abandoned.  SOLO mode has no physical doorway sensor: Nav2 obstacle
avoidance remains the last line of defence.
"""

import math
import threading
import time

import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

from multi_robot_coordination.msg import AreaRequest, CoordinationState
from multi_robot_coordination.srv import (
    RequestArea, ReleaseArea, PeerOverride, DeclarePlan)

from tf2_ros import Buffer, TransformListener


class CoordinatorNode(Node):

    def __init__(self):
        super().__init__('coordinator_node')

        self.declare_parameter('robot_id', 'dojo_robot')
        self.declare_parameter('peer_robot_id', 'four_wheels_robot')
        self.declare_parameter('base_frame', 'dojo_robot/base_footprint')
        self.declare_parameter('map_frame', 'map')

        self.declare_parameter('heartbeat_period_sec', 0.5)
        self.declare_parameter('heartbeat_timeout_sec', 2.0)
        self.declare_parameter('request_collection_window_sec', 0.25)
        self.declare_parameter('request_timeout_sec', 3.0)
        self.declare_parameter('request_resend_sec', 0.5)
        self.declare_parameter('recovery_stable_sec', 1.0)
        self.declare_parameter('reconcile_grace_sec', 2.0)
        self.declare_parameter('inbound_ttl_sec', 10.0)

        # Both robots MUST use the same quantum. Distances that fall in the
        # same bucket count as equal, so the time and id rules can decide.
        self.declare_parameter('priority_quantum_m', 0.05)

        # Comma separated area ids. Empty means accept any area id.
        self.declare_parameter('known_areas', '')

        # Dangerous: only enable if an operator accepts that a silent peer
        # may still be physically inside an entrance.
        self.declare_parameter('release_on_peer_timeout', False)
        self.declare_parameter('peer_dead_release_sec', 30.0)

        # Dead-peer handling.
        self.declare_parameter('config_file', '')
        self.declare_parameter(
            'peer_base_frame', 'four_wheels_robot/base_footprint')
        self.declare_parameter('hold_silent_clear_sec', 10.0)
        self.declare_parameter('pending_silent_abort_sec', 10.0)
        self.declare_parameter('allow_operator_override', True)
        self.declare_parameter('operator_min_silence_sec', 5.0)
        self.declare_parameter('auto_clear_dead_peer', True)
        self.declare_parameter('auto_clear_silence_sec', 30.0)
        self.declare_parameter('auto_clear_tf_frozen_sec', 10.0)
        self.declare_parameter('auto_zone_margin_m', 0.8)
        self.declare_parameter('allow_maneuver_around_dead_peer', True)

        # Route plans.
        self.declare_parameter('plan_settle_sec', 1.0)
        self.declare_parameter('plan_max_age_sec', 600.0)

        self.robot_id = self.get_parameter('robot_id').value
        self.peer_id = self.get_parameter('peer_robot_id').value
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        self.heartbeat_timeout = float(
            self.get_parameter('heartbeat_timeout_sec').value)
        self.collection_window = float(
            self.get_parameter('request_collection_window_sec').value)
        self.request_timeout = float(
            self.get_parameter('request_timeout_sec').value)
        self.request_resend = float(
            self.get_parameter('request_resend_sec').value)
        self.recovery_stable = float(
            self.get_parameter('recovery_stable_sec').value)
        self.reconcile_grace = float(
            self.get_parameter('reconcile_grace_sec').value)
        self.inbound_ttl = float(
            self.get_parameter('inbound_ttl_sec').value)
        self.priority_quantum = float(
            self.get_parameter('priority_quantum_m').value)
        self.release_on_peer_timeout = bool(
            self.get_parameter('release_on_peer_timeout').value)
        self.peer_dead_release = float(
            self.get_parameter('peer_dead_release_sec').value)

        self.peer_base_frame = self.get_parameter('peer_base_frame').value
        self.hold_silent_clear = float(
            self.get_parameter('hold_silent_clear_sec').value)
        self.pending_silent_abort = float(
            self.get_parameter('pending_silent_abort_sec').value)
        self.allow_operator_override = bool(
            self.get_parameter('allow_operator_override').value)
        self.operator_min_silence = float(
            self.get_parameter('operator_min_silence_sec').value)
        self.auto_clear_dead_peer = bool(
            self.get_parameter('auto_clear_dead_peer').value)
        self.auto_clear_silence = float(
            self.get_parameter('auto_clear_silence_sec').value)
        self.auto_clear_tf_frozen = float(
            self.get_parameter('auto_clear_tf_frozen_sec').value)
        self.auto_zone_margin = float(
            self.get_parameter('auto_zone_margin_m').value)
        self.allow_maneuver = bool(
            self.get_parameter('allow_maneuver_around_dead_peer').value)
        self.plan_settle = float(
            self.get_parameter('plan_settle_sec').value)
        self.plan_max_age = float(
            self.get_parameter('plan_max_age_sec').value)

        self.zones = {}
        config_file = str(self.get_parameter('config_file').value)
        if config_file:
            try:
                self.zones = self.load_zones(config_file)
            except Exception as exc:
                self.get_logger().error(
                    f'Could not load doorway zones from {config_file}: {exc}')
        if self.auto_clear_dead_peer and not self.zones:
            self.get_logger().warning(
                'auto_clear_dead_peer needs config_file with the areas; '
                'automatic dead-peer handling is disabled')

        known = str(self.get_parameter('known_areas').value)
        self.known_areas = {a.strip() for a in known.split(',') if a.strip()}

        qos = QoSProfile(
            depth=20,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE)

        self.request_pub = self.create_publisher(
            AreaRequest, '/coordination/requests', qos)
        self.state_pub = self.create_publisher(
            CoordinationState, '/coordination/robot_states', qos)

        self.request_sub = self.create_subscription(
            AreaRequest, '/coordination/requests',
            self.request_callback, qos)
        self.state_sub = self.create_subscription(
            CoordinationState, '/coordination/robot_states',
            self.state_callback, qos)

        self.request_srv = self.create_service(
            RequestArea, '~/request_area', self.request_service)
        self.release_srv = self.create_service(
            ReleaseArea, '~/release_area', self.release_service)
        self.override_srv = self.create_service(
            PeerOverride, '~/peer_override', self.peer_override_service)
        self.plan_srv = self.create_service(
            DeclarePlan, '~/declare_plan', self.declare_plan_service)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.lock = threading.RLock()

        self.request_counter = 0
        # Seeded from wall time so a restarted robot never reuses the epochs
        # of its previous run (the peer may still remember them).
        self.epoch_counter = int(time.time()) & 0xFFFFFFFF

        # This robot's own request, while it is being negotiated.
        # Stages: 'collecting', 'awaiting_confirm'.
        self.pending = None

        # Highest request id of this robot that ended WITHOUT becoming a
        # reservation (denied, yielded, timed out, aborted).
        self.ended_request_id = 0

        # Requests received from the peer.
        self.inbound_requests = {}

        # Temporary holds created when this robot ACKs a peer request.
        self.peer_holds = {}

        # Reservations the peer owns (it sent GRANT, this robot CONFIRMed).
        self.remote_grants = {}

        # This robot's own confirmed reservation.
        self.reserved_area = ''
        self.reservation_id = 0
        self.reservation_epoch = 0
        self.reservation_direction = AreaRequest.ENTERING
        self.has_reservation = False

        # This robot's declared route plan (see the module docstring).
        self.plan = None
        self.plan_declared_at = 0.0
        # When the peer's current plan id was first seen (local clock).
        self.peer_plan_seen_id = 0
        self.peer_plan_first_seen = 0.0

        self.peer_state = None
        self.peer_last_seen = 0.0
        self.ok_since = None

        # Dead-peer bookkeeping. The ROS clock is used for silence and TF
        # freezing so that a paused simulation never looks like a dead peer.
        self.peer_last_seen_ros = None
        self.peer_tf_pose = None
        self.peer_tf_stamp = None
        self.peer_tf_changed = None
        self.solo_mode = False
        self.solo_source = ''
        self.released_keys = {}
        self.conflict_logged = False
        self.last_block_log = 0.0
        self.logged_orders = set()

        self.availability = CoordinationState.RECOVERY_PENDING

        self.create_timer(
            float(self.get_parameter('heartbeat_period_sec').value),
            self.publish_state)
        self.create_timer(0.05, self.process_protocol)
        self.create_timer(0.2, self.check_peer)
        self.create_timer(0.5, self.sample_peer_tf)

        self.get_logger().info(
            f'Coordinator started: {self.robot_id}, peer={self.peer_id}')

    # ---------------------------------------------------------------
    # General helpers
    # ---------------------------------------------------------------

    def now_msg(self):
        return self.get_clock().now().to_msg()

    @staticmethod
    def stamp_key(stamp):
        return (int(stamp.sec), int(stamp.nanosec))

    def quantize(self, distance):
        if self.priority_quantum > 0.0:
            return int(math.floor(
                float(distance) / self.priority_quantum + 0.5))
        return float(distance)

    def own_priority_key(self, pending):
        return (
            self.quantize(pending['distance']),
            pending['request_stamp'],
            self.robot_id)

    def peer_priority_key(self, msg):
        return (
            self.quantize(msg.priority_distance),
            self.stamp_key(msg.request_time),
            msg.robot_id)

    def make_message(self, target, area, action, request_id, epoch,
                     direction=AreaRequest.ENTERING,
                     distance=0.0, owner=''):
        msg = AreaRequest()
        msg.robot_id = self.robot_id
        msg.target_robot_id = target
        msg.area_id = area
        msg.action = action
        msg.direction = direction
        msg.request_id = request_id
        msg.epoch = epoch
        msg.priority_distance = float(distance)
        msg.request_time = self.now_msg()
        msg.reservation_owner = owner
        return msg

    def publish_response(self, original, action, text):
        response = self.make_message(
            original.robot_id,
            original.area_id,
            action,
            original.request_id,
            original.epoch,
            original.direction,
            original.priority_distance,
            self.robot_id if action == AreaRequest.ACK else
            original.reservation_owner)

        response.message = text
        self.request_pub.publish(response)

    def send_release(self, area, request_id, epoch, direction, text):
        msg = self.make_message(
            self.peer_id, area, AreaRequest.RELEASE,
            request_id, epoch, direction, 0.0, self.robot_id)
        msg.message = text
        self.request_pub.publish(msg)

    def end_pending(self, reason, notify):
        """Finish this robot's own request WITHOUT a reservation."""
        p = self.pending
        if p is None:
            return

        self.pending = None
        self.ended_request_id = max(
            self.ended_request_id, p['request_id'])

        self.get_logger().info(
            f'Request {p["request_id"]} for {p["area_id"]} ended: {reason}')

        if notify:
            # Clears any hold the peer may have created for this request.
            self.send_release(
                p['area_id'], p['request_id'], p['epoch'],
                p['direction'], f'Request ended: {reason}')

        self.publish_state()

    @staticmethod
    def same_ids(entry, robot_id, request_id, epoch):
        return (
            entry['robot_id'] == robot_id and
            entry['request_id'] == request_id and
            entry['epoch'] == epoch)

    # ---------------------------------------------------------------
    # Robot pose and state publication
    # ---------------------------------------------------------------

    def get_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time())

            x = transform.transform.translation.x
            y = transform.transform.translation.y

            q = transform.transform.rotation

            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))

            return x, y, yaw

        except Exception:
            return None

    def publish_state(self):
        with self.lock:
            pose = self.get_pose()

            if pose is None:
                x = y = yaw = float('nan')
            else:
                x, y, yaw = pose

            state = CoordinationState()
            state.robot_id = self.robot_id
            state.x = x
            state.y = y
            state.yaw = yaw

            # Own request being negotiated.
            if self.pending:
                state.requested_area = self.pending['area_id']
                state.requested_request_id = self.pending['request_id']
                state.requested_epoch = self.pending['epoch']
            else:
                state.requested_area = ''
                state.requested_request_id = 0
                state.requested_epoch = 0

            state.ended_request_id = self.ended_request_id

            # Own confirmed reservation ONLY. Never the peer's.
            if self.has_reservation:
                state.reserved_area = self.reserved_area
                state.request_id = self.reservation_id
                state.reservation_epoch = self.reservation_epoch
                state.reservation_direction = self.reservation_direction
                state.has_reservation = True
                state.current_area = self.reserved_area
            else:
                state.reserved_area = ''
                state.request_id = 0
                state.reservation_epoch = 0
                state.reservation_direction = (
                    CoordinationState.DIRECTION_UNKNOWN)
                state.has_reservation = False
                state.current_area = ''

            # What this robot is holding or has granted for the peer.
            held = [(g['recorded'], a, g)
                    for a, g in self.remote_grants.items()]
            held += [(h['created'], a, h)
                     for a, h in self.peer_holds.items()]
            if held:
                # The peer has one live request, so this is normally the
                # only entry; if a stale one lingers, report the newest.
                _, area, entry = max(held, key=lambda item: item[0])
                state.peer_reserved_area = area
                state.peer_reserved_request_id = entry['request_id']
                state.peer_reserved_epoch = entry['epoch']
            else:
                state.peer_reserved_area = ''
                state.peer_reserved_request_id = 0
                state.peer_reserved_epoch = 0

            if self.plan is not None:
                state.plan_id = self.plan['plan_id']
                state.plan_time = self.plan['time_msg']
                state.plan_areas = [d['area'] for d in self.plan['doors']]
                state.plan_directions = [
                    int(d['direction']) for d in self.plan['doors']]
                state.plan_distances = [
                    float(d['distance']) for d in self.plan['doors']]
            else:
                state.plan_id = 0
                state.plan_areas = []
                state.plan_directions = []
                state.plan_distances = []

            state.is_waiting = self.pending is not None
            state.is_moving = False
            state.availability_status = self.availability
            state.last_update = self.now_msg()

            self.state_pub.publish(state)

    # ---------------------------------------------------------------
    # Peer state and communication monitoring
    # ---------------------------------------------------------------

    def state_callback(self, msg):
        if msg.robot_id != self.peer_id:
            return

        with self.lock:
            self.peer_state = msg
            self.peer_last_seen = time.monotonic()
            self.peer_last_seen_ros = self.ros_now()

            if msg.plan_id != self.peer_plan_seen_id:
                self.peer_plan_seen_id = msg.plan_id
                self.peer_plan_first_seen = time.monotonic()
                if msg.plan_id:
                    self.log_agreed_order()

            if self.solo_mode:
                self.exit_solo('peer heartbeat received')

            if self.availability in (
                    CoordinationState.COMMUNICATION_LOST,
                    CoordinationState.RECOVERY_PENDING):
                self.availability = CoordinationState.RECOVERING
                self.ok_since = None

    def check_peer(self):
        with self.lock:
            now = time.monotonic()

            if self.peer_last_seen == 0.0:
                self.availability = (
                    CoordinationState.SOLO if self.solo_mode else
                    CoordinationState.RECOVERY_PENDING)
                self.silent_housekeeping()
                return

            age = now - self.peer_last_seen

            if age > self.heartbeat_timeout:
                if self.solo_mode:
                    self.availability = CoordinationState.SOLO
                else:
                    if (self.availability !=
                            CoordinationState.COMMUNICATION_LOST):
                        self.get_logger().warning(
                            'Peer heartbeat lost; failing closed')
                        # Stale unprocessed requests must not be answered
                        # later.
                        self.inbound_requests.clear()
                    self.availability = CoordinationState.COMMUNICATION_LOST
                self.ok_since = None

                if (self.release_on_peer_timeout and
                        age > self.peer_dead_release):
                    self.clear_peer_blockers()

                self.silent_housekeeping()
                return

            # The peer proves it can hear us only when it reports ACTIVE or
            # RECOVERING (both are entered only after hearing a heartbeat).
            peer_ok = self.peer_state.availability_status in (
                CoordinationState.ACTIVE,
                CoordinationState.RECOVERING)

            if self.availability == CoordinationState.ACTIVE:
                if not peer_ok:
                    self.get_logger().warning(
                        'Peer cannot confirm it hears us; leaving ACTIVE')
                    self.availability = CoordinationState.RECOVERING
                    self.ok_since = None

            elif self.availability == CoordinationState.RECOVERING:
                if not peer_ok:
                    self.ok_since = None
                else:
                    if self.ok_since is None:
                        self.ok_since = now
                    if now - self.ok_since >= self.recovery_stable:
                        self.availability = CoordinationState.ACTIVE
                        self.get_logger().info('Coordinator ACTIVE')
                        self.publish_state()

            else:
                self.availability = CoordinationState.RECOVERING
                self.ok_since = None

            if self.availability == CoordinationState.ACTIVE:
                self.reconcile()

    def clear_peer_blockers(self):
        if self.peer_holds or self.remote_grants:
            self.get_logger().warning(
                'release_on_peer_timeout: clearing holds and grants '
                'owned by the silent peer')
            self.peer_holds.clear()
            self.remote_grants.clear()
            self.publish_state()

    def reconcile(self):
        """
        Compare local holds/grants with the peer's latest heartbeat and
        clear anything the peer no longer knows about (for example after a
        lost RELEASE). Only runs while the peer is alive and ACTIVE.
        """
        peer = self.peer_state
        seen = self.peer_last_seen
        grace = self.reconcile_grace

        def peer_pending(area, rid, epoch):
            return (peer.requested_area == area and
                    peer.requested_request_id == rid and
                    peer.requested_epoch == epoch)

        def peer_reserved(area, rid, epoch):
            return (peer.has_reservation and
                    peer.reserved_area == area and
                    peer.request_id == rid and
                    peer.reservation_epoch == epoch)

        changed = False

        # The peer reports a reservation this robot does not know about
        # (after a restart, an operator override, or a timeout release).
        # Never hand that entrance to anyone else: adopt it again.
        if peer.has_reservation:
            area = peer.reserved_area
            key = (self.peer_id, area, peer.request_id,
                   peer.reservation_epoch)

            if area not in self.remote_grants and \
                    key not in self.released_keys:
                if self.has_reservation and self.reserved_area == area:
                    if not self.conflict_logged:
                        self.get_logger().error(
                            f'CONFLICT: both robots report a reservation '
                            f'for {area}. Operator attention required.')
                        self.conflict_logged = True
                else:
                    if (self.pending is not None and
                            self.pending['area_id'] == area):
                        self.end_pending(
                            'peer owns this entrance', notify=True)
                    self.peer_holds.pop(area, None)
                    self.remote_grants[area] = {
                        'robot_id': self.peer_id,
                        'request_id': peer.request_id,
                        'epoch': peer.reservation_epoch,
                        'direction': peer.reservation_direction,
                        'recorded': time.monotonic()
                    }
                    self.get_logger().warning(
                        f'Peer reports a reservation on {area} that was '
                        f'not on record; adopting it')
                    changed = True
        else:
            self.conflict_logged = False

        for area, hold in list(self.peer_holds.items()):
            if seen - hold['created'] < grace:
                continue
            if (peer_pending(area, hold['request_id'], hold['epoch']) or
                    peer_reserved(area, hold['request_id'], hold['epoch'])):
                continue
            self.get_logger().warning(
                f'Clearing stale hold on {area} '
                f'(peer no longer requests it)')
            del self.peer_holds[area]
            changed = True

        for area, grant in list(self.remote_grants.items()):
            if seen - grant['recorded'] < grace:
                continue
            if (peer_pending(area, grant['request_id'], grant['epoch']) or
                    peer_reserved(
                        area, grant['request_id'], grant['epoch'])):
                continue
            self.get_logger().warning(
                f'Clearing stale grant on {area} '
                f'(peer no longer reports owning it)')
            del self.remote_grants[area]
            changed = True

        p = self.pending
        if p is not None and p['stage'] == 'awaiting_confirm':
            if seen - p['grant_started'] >= grace:
                shown = (
                    peer.peer_reserved_area == p['area_id'] and
                    peer.peer_reserved_request_id == p['request_id'] and
                    peer.peer_reserved_epoch == p['epoch'])
                if not shown:
                    self.end_pending(
                        'peer no longer holds the entrance for us',
                        notify=True)
                    changed = True

        if changed:
            self.publish_state()

    # ---------------------------------------------------------------
    # Dead peer handling (operator override, automatic clearing, SOLO)
    # ---------------------------------------------------------------

    def ros_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def silence_ros(self):
        if self.peer_last_seen_ros is None:
            return float('inf')
        return self.ros_now() - self.peer_last_seen_ros

    def load_zones(self, path):
        """Doorway zone per area: bounding box of lines and staging poses."""
        with open(path, 'r', encoding='utf-8') as stream:
            config = yaml.safe_load(stream)

        zones = {}
        for area_id, area in config['areas'].items():
            points = [tuple(p) for p in area['entry_line']]
            points += [tuple(p) for p in area['exit_line']]
            points.append(tuple(area['outside_staging_pose'][:2]))
            points.append(tuple(area['inside_staging_pose'][:2]))
            xs = [float(p[0]) for p in points]
            ys = [float(p[1]) for p in points]
            zones[area_id] = (min(xs), min(ys), max(xs), max(ys))
        return zones

    def peer_outside_zone(self, area_id):
        """True only when the peer's last known pose is clearly outside."""
        zone = self.zones.get(area_id)
        pose = self.peer_tf_pose

        if zone is None or pose is None:
            return False

        m = self.auto_zone_margin
        x, y = pose
        inside = (zone[0] - m <= x <= zone[2] + m and
                  zone[1] - m <= y <= zone[3] + m)
        return not inside

    def sample_peer_tf(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.peer_base_frame,
                rclpy.time.Time())
        except Exception:
            return

        stamp = (int(transform.header.stamp.sec),
                 int(transform.header.stamp.nanosec))

        with self.lock:
            now = self.ros_now()
            if stamp != self.peer_tf_stamp:
                self.peer_tf_stamp = stamp
                self.peer_tf_changed = now
            self.peer_tf_pose = (
                transform.transform.translation.x,
                transform.transform.translation.y)

    def peer_tf_frozen_for(self):
        if self.peer_tf_changed is None:
            return None
        return self.ros_now() - self.peer_tf_changed

    def rate_limited_warning(self, text):
        now = time.monotonic()
        if now - self.last_block_log >= 30.0:
            self.last_block_log = now
            self.get_logger().warning(text)

    def silent_housekeeping(self):
        """Runs while the peer is silent."""
        silence = self.silence_ros()
        changed = False

        # A hold cannot become a reservation without our CONFIRM, so a
        # silent peer's hold is safe to drop.
        if self.peer_holds and silence >= self.hold_silent_clear:
            self.get_logger().warning(
                'Dropping holds created for a silent peer')
            self.peer_holds.clear()
            changed = True

        # We sent GRANT but the peer never CONFIRMed and is silent. We hold
        # no reservation yet, so abandoning is safe.
        p = self.pending
        if (p is not None and p['stage'] == 'awaiting_confirm' and
                silence >= self.pending_silent_abort):
            self.end_pending(
                'peer is silent; cannot complete the handshake',
                notify=False)
            changed = True

        if (self.auto_clear_dead_peer and self.zones and
                not self.solo_mode and
                silence >= self.auto_clear_silence):
            frozen = self.peer_tf_frozen_for()
            if frozen is not None and frozen >= self.auto_clear_tf_frozen:
                self.enter_solo(
                    'auto',
                    f'peer silent for {silence:.0f}s and its TF frozen '
                    f'for {frozen:.0f}s')
                changed = False

        if self.solo_mode and self.solo_source == 'auto':
            if self.solo_clear_grants_auto():
                changed = True

        if changed:
            self.publish_state()

    def solo_clear_grants_auto(self):
        """Clear grants of the dead peer, but only outside the doorway."""
        cleared = False
        for area in list(self.remote_grants):
            if self.peer_outside_zone(area):
                del self.remote_grants[area]
                self.get_logger().warning(
                    f'Peer is silent, frozen and outside the {area} zone: '
                    f'clearing its reservation')
                cleared = True
            else:
                self.rate_limited_warning(
                    f'Not clearing the peer reservation on {area}: the '
                    f'peer may be inside the doorway zone. ' +
                    ('A request for this entrance will proceed DEGRADED '
                     '(Nav2 must find a way past the silent robot).'
                     if self.allow_maneuver else
                     'Use the operator override after checking.'))
        return cleared

    def enter_solo(self, source, why):
        self.solo_mode = True
        self.solo_source = source
        self.availability = CoordinationState.SOLO
        self.ok_since = None

        self.get_logger().warning(
            f'SOLO mode ({source}): {why}. The peer is treated as absent '
            f'and the handshake is bypassed until it is heard again.')

        if self.pending is not None:
            self.end_pending('entering SOLO mode', notify=False)

        self.peer_holds.clear()

        if source == 'operator':
            self.remote_grants.clear()
        else:
            self.solo_clear_grants_auto()

        self.publish_state()

    def exit_solo(self, reason):
        if not self.solo_mode:
            return

        self.solo_mode = False
        self.solo_source = ''
        self.ok_since = None

        if self.peer_last_seen == 0.0:
            self.availability = CoordinationState.RECOVERY_PENDING
        elif (time.monotonic() - self.peer_last_seen >
                self.heartbeat_timeout):
            self.availability = CoordinationState.COMMUNICATION_LOST
        else:
            self.availability = CoordinationState.RECOVERING

        self.get_logger().warning(f'Leaving SOLO mode: {reason}')
        self.publish_state()

    def solo_request(self, request, response):
        area = request.area_id
        degraded = False

        if self.solo_source == 'auto':
            self.solo_clear_grants_auto()
            if not self.peer_outside_zone(area):
                if not self.allow_maneuver:
                    return self.fail(
                        response,
                        f'BUSY: the silent peer may be inside {area}; '
                        f'use the operator override after checking')
                # The silent peer may be sitting in the doorway. Grant the
                # entrance anyway; Nav2 must find a way past it or fail.
                degraded = True
                self.remote_grants.pop(area, None)
                self.peer_holds.pop(area, None)

        # Only an entrance held for the silent peer blocks THIS request.
        if area in self.remote_grants or area in self.peer_holds:
            return self.fail(
                response,
                'BUSY: this entrance is still held for the silent peer; '
                'use the operator override after checking the doorway')

        self.request_counter += 1
        self.epoch_counter = (self.epoch_counter + 1) & 0xFFFFFFFF

        self.has_reservation = True
        self.reserved_area = request.area_id
        self.reservation_id = self.request_counter
        self.reservation_epoch = self.epoch_counter
        self.reservation_direction = request.direction

        self.get_logger().warning(
            f'Reservation for {request.area_id} granted in SOLO mode '
            f'(peer absent{", DEGRADED: peer may block the doorway" if degraded else ""}), '
            f'id={self.reservation_id}')

        self.publish_state()

        response.accepted = True
        response.message = (
            'DEGRADED: reservation granted in SOLO mode; the silent peer '
            'may be blocking the doorway, relying on Nav2 obstacle '
            'avoidance' if degraded else
            'Reservation granted in SOLO mode (peer absent)')
        response.request_id = self.reservation_id
        response.reservation_epoch = self.reservation_epoch
        return response

    def peer_override_service(self, request, response):
        with self.lock:
            if not self.allow_operator_override:
                response.accepted = False
                response.message = 'Operator override is disabled'
                return response

            if not request.enable:
                was = self.solo_mode
                self.exit_solo('cancelled by operator')
                response.accepted = True
                response.message = (
                    'SOLO mode cancelled' if was else
                    'SOLO mode was not active')
                return response

            if not request.operator_confirms_clear:
                response.accepted = False
                response.message = (
                    'Refused: set operator_confirms_clear only after '
                    'physically verifying that the peer robot is not in, '
                    'and will not enter, any shared entrance')
                return response

            silence = self.silence_ros()
            if silence < self.operator_min_silence:
                response.accepted = False
                response.message = (
                    f'Refused: the peer was heard {silence:.1f}s ago. '
                    f'It is still alive; its reservation is real or will '
                    f'be reconciled automatically')
                return response

            if self.solo_mode and self.solo_source == 'operator':
                response.accepted = True
                response.message = 'SOLO mode already active'
                return response

            if self.solo_mode:
                # Upgrade an automatic SOLO session: the operator has
                # verified the doorway, so the pose checks no longer apply.
                self.solo_source = 'operator'
                self.remote_grants.clear()
                self.peer_holds.clear()
                self.get_logger().warning(
                    'SOLO mode upgraded by the operator: the peer grant '
                    'is cleared without the doorway pose check')
                self.publish_state()

                response.accepted = True
                response.message = (
                    'SOLO mode upgraded: the operator override replaces '
                    'the automatic doorway checks')
                return response

            self.enter_solo('operator', 'operator override')

            response.accepted = True
            response.message = (
                'SOLO mode active: the peer is treated as absent. It ends '
                'automatically when the peer is heard again')
            return response

    # ---------------------------------------------------------------
    # Incoming protocol messages
    # ---------------------------------------------------------------

    def request_callback(self, msg):
        if msg.robot_id == self.robot_id:
            return

        if msg.robot_id != self.peer_id:
            return

        if msg.target_robot_id not in ('', self.robot_id):
            return

        with self.lock:

            if msg.action == AreaRequest.REQUEST:
                self.handle_request(msg)

            elif msg.action == AreaRequest.ACK:
                self.handle_ack(msg)

            elif msg.action == AreaRequest.DENY:
                self.handle_deny(msg)

            elif msg.action == AreaRequest.GRANT:
                self.handle_grant(msg)

            elif msg.action == AreaRequest.CONFIRM:
                self.handle_confirm(msg)

            elif msg.action == AreaRequest.RELEASE:
                self.handle_release(msg)

            elif msg.action == AreaRequest.STATE_SYNC:
                self.handle_state_sync(msg)

    def handle_request(self, msg):
        key = (
            msg.robot_id,
            msg.area_id,
            msg.request_id,
            msg.epoch
        )

        existing = self.inbound_requests.get(key)

        if existing is not None:
            # Duplicate (the requester resends until it hears back).
            if existing['response'] == AreaRequest.ACK:
                self.publish_response(
                    msg, AreaRequest.ACK,
                    'Request previously acknowledged')
            elif existing['response'] == AreaRequest.DENY:
                self.publish_response(
                    msg, AreaRequest.DENY,
                    'Request previously denied')
            return

        self.inbound_requests[key] = {
            'message': msg,
            'received': time.monotonic(),
            'response': None
        }

    def handle_ack(self, msg):
        p = self.pending

        if p is None:
            return

        if (msg.area_id != p['area_id'] or
                msg.request_id != p['request_id'] or
                msg.epoch != p['epoch']):
            return

        if p['stage'] != 'collecting':
            return

        if not p['peer_ack']:
            p['peer_ack'] = True
            p['ack_received'] = time.monotonic()

    def handle_deny(self, msg):
        p = self.pending

        if p is None:
            return

        if (msg.area_id == p['area_id'] and
                msg.request_id == p['request_id'] and
                msg.epoch == p['epoch'] and
                p['stage'] == 'collecting'):
            p['denied'] = True

    def handle_grant(self, msg):
        existing = self.remote_grants.get(msg.area_id)

        # Duplicate GRANT: repeat CONFIRM without creating anything new.
        if existing is not None:
            if self.same_ids(
                    existing, msg.robot_id, msg.request_id, msg.epoch):
                self.publish_response(
                    msg, AreaRequest.CONFIRM,
                    'Grant already confirmed')
            return

        hold = self.peer_holds.get(msg.area_id)

        # A GRANT is valid only if this robot previously ACKed the exact
        # request and still holds the entrance for it.
        if hold is None:
            return

        if not self.same_ids(
                hold, msg.robot_id, msg.request_id, msg.epoch):
            return

        if self.availability != CoordinationState.ACTIVE:
            return

        self.remote_grants[msg.area_id] = {
            'robot_id': msg.robot_id,
            'request_id': msg.request_id,
            'epoch': msg.epoch,
            'direction': msg.direction,
            'recorded': time.monotonic()
        }

        del self.peer_holds[msg.area_id]

        self.publish_response(
            msg, AreaRequest.CONFIRM,
            'Grant accepted; peer reservation recorded')
        self.publish_state()

    def handle_confirm(self, msg):
        p = self.pending

        if p is None:
            return

        if (msg.area_id != p['area_id'] or
                msg.request_id != p['request_id'] or
                msg.epoch != p['epoch']):
            return

        if p['stage'] != 'awaiting_confirm':
            return

        # Only CONFIRM completes the local reservation.
        self.has_reservation = True
        self.reserved_area = p['area_id']
        self.reservation_id = p['request_id']
        self.reservation_epoch = p['epoch']
        self.reservation_direction = p['direction']

        self.pending = None

        self.get_logger().info(
            f'Reservation confirmed for {self.reserved_area}, '
            f'id={self.reservation_id}, epoch={self.reservation_epoch}')

        self.publish_state()

    def handle_release(self, msg):
        self.released_keys[
            (msg.robot_id, msg.area_id, msg.request_id, msg.epoch)
        ] = time.monotonic()

        # The requester withdrew a request that this robot has not answered
        # yet: never ACK it later.
        entry = self.inbound_requests.get(
            (msg.robot_id, msg.area_id, msg.request_id, msg.epoch))

        if entry is not None and entry['response'] is None:
            entry['response'] = AreaRequest.DENY

        grant = self.remote_grants.get(msg.area_id)

        if grant is not None and self.same_ids(
                grant, msg.robot_id, msg.request_id, msg.epoch):
            del self.remote_grants[msg.area_id]
            self.get_logger().info(
                f'Peer released entrance {msg.area_id}')
            self.publish_state()
            return

        # A RELEASE can also clear an acknowledged temporary hold,
        # but only when the transaction identifiers match.
        hold = self.peer_holds.get(msg.area_id)

        if hold is not None and self.same_ids(
                hold, msg.robot_id, msg.request_id, msg.epoch):
            del self.peer_holds[msg.area_id]
            self.publish_state()

    def handle_state_sync(self, msg):
        # Informational only. It never creates or releases reservations.
        self.get_logger().debug(
            f'Received state sync from {msg.robot_id}')

    # ---------------------------------------------------------------
    # Route plans: order of passage agreed before the journey starts
    # ---------------------------------------------------------------

    def own_plan_entry(self, area):
        if self.plan is None:
            return None
        for door in self.plan['doors']:
            if door['area'] == area:
                return door
        return None

    def peer_plan_entry(self, area):
        """(direction, distance) of the peer's next use of this door."""
        peer = self.peer_state
        if peer is None or peer.plan_id == 0:
            return None
        if time.monotonic() - self.peer_plan_first_seen > self.plan_max_age:
            return None
        for a, direction, distance in zip(
                peer.plan_areas, peer.plan_directions,
                peer.plan_distances):
            if a == area:
                return direction, distance
        return None

    def order_vs_peer(self, area):
        """
        'first' / 'after' when BOTH plans use this door, else None.
        Both robots evaluate the same key on the same two frozen plans,
        so they always agree.
        """
        if self.solo_mode or self.plan is None:
            return None

        mine = self.own_plan_entry(area)
        theirs = self.peer_plan_entry(area)
        if mine is None or theirs is None:
            return None

        own_key = (
            self.quantize(mine['distance']),
            self.plan['stamp'],
            self.robot_id)
        peer_key = (
            self.quantize(theirs[1]),
            self.stamp_key(self.peer_state.plan_time),
            self.peer_id)

        return 'first' if own_key < peer_key else 'after'

    def log_agreed_order(self):
        if self.plan is None or self.peer_state is None:
            return
        for door in self.plan['doors']:
            area = door['area']
            order = self.order_vs_peer(area)
            if order is None:
                continue
            first, second = (
                (self.robot_id, self.peer_id) if order == 'first'
                else (self.peer_id, self.robot_id))
            key = (area, self.plan['plan_id'], self.peer_plan_seen_id)
            if key in self.logged_orders:
                continue
            self.logged_orders.add(key)
            self.get_logger().info(
                f'Route plan agreed for {area}: {first} passes first, '
                f'then {second}')

    def plan_door_passed(self, area):
        """The robot has passed this door: remove it from the plan."""
        if self.plan is None:
            return
        for index, door in enumerate(self.plan['doors']):
            if door['area'] == area:
                del self.plan['doors'][index]
                break

    def declare_plan_service(self, request, response):
        with self.lock:
            response.plan_id = 0

            if request.retract:
                had = self.plan is not None
                self.plan = None
                self.publish_state()
                response.accepted = True
                response.message = (
                    'Route plan withdrawn' if had else 'No plan was active')
                return response

            count = len(request.area_ids)
            if (len(request.directions) != count or
                    len(request.distances) != count):
                response.accepted = False
                response.message = (
                    'INVALID: area_ids, directions and distances differ '
                    'in length')
                return response

            for area, direction, distance in zip(
                    request.area_ids, request.directions,
                    request.distances):
                if self.known_areas and area not in self.known_areas:
                    response.accepted = False
                    response.message = f'INVALID: unknown area {area}'
                    return response
                if direction not in (
                        AreaRequest.ENTERING, AreaRequest.EXITING):
                    response.accepted = False
                    response.message = 'INVALID: bad direction'
                    return response
                if not math.isfinite(distance) or distance < 0.0:
                    response.accepted = False
                    response.message = 'INVALID: bad route distance'
                    return response

            if count == 0:
                self.plan = None
                self.publish_state()
                response.accepted = True
                response.message = 'No shared entrances on this route'
                return response

            self.epoch_counter = (self.epoch_counter + 1) & 0xFFFFFFFF
            plan_id = self.epoch_counter or 1
            time_msg = self.now_msg()

            self.plan = {
                'plan_id': plan_id,
                'time_msg': time_msg,
                'stamp': self.stamp_key(time_msg),
                'doors': [
                    {'area': a, 'direction': d, 'distance': float(x)}
                    for a, d, x in zip(
                        request.area_ids, request.directions,
                        request.distances)],
            }
            self.plan_declared_at = time.monotonic()
            self.publish_state()

            self.get_logger().info(
                'Route plan declared: ' + ', '.join(
                    f'{d["area"]} ({d["distance"]:.1f} m)'
                    for d in self.plan['doors']))
            self.log_agreed_order()

            response.accepted = True
            response.plan_id = plan_id
            response.message = (
                f'Route plan declared with {count} shared entrance(s)')
            return response

    # ---------------------------------------------------------------
    # Request service
    # ---------------------------------------------------------------

    @staticmethod
    def fail(response, message, request_id=0, epoch=0):
        response.accepted = False
        response.message = message
        response.request_id = request_id
        response.reservation_epoch = epoch
        return response

    def request_service(self, request, response):
        # Messages starting with 'BUSY:' are retryable. Messages starting
        # with 'INVALID:' are not.
        with self.lock:
            if request.area_id == '':
                return self.fail(response, 'INVALID: area id is empty')

            if self.known_areas and request.area_id not in self.known_areas:
                return self.fail(
                    response, f'INVALID: unknown area {request.area_id}')

            if request.direction not in (
                    RequestArea.Request.ENTERING,
                    RequestArea.Request.EXITING):
                return self.fail(
                    response, 'INVALID: bad reservation direction')

            if not math.isfinite(request.priority_distance):
                return self.fail(
                    response, 'INVALID: priority distance is not finite')

            if request.priority_distance < 0.0:
                return self.fail(
                    response, 'INVALID: priority distance is negative')

            if (self.availability != CoordinationState.ACTIVE and
                    not self.solo_mode):
                return self.fail(
                    response,
                    'BUSY: peer communication is not confirmed; '
                    'failing closed')

            if self.has_reservation:
                same = self.reserved_area == request.area_id
                response.accepted = same
                response.message = (
                    'Already holding this confirmed reservation'
                    if same else
                    'BUSY: another entrance is already reserved')
                response.request_id = self.reservation_id if same else 0
                response.reservation_epoch = (
                    self.reservation_epoch if same else 0)
                return response

            if self.pending:
                if (self.pending['area_id'] == request.area_id and
                        self.pending['direction'] == request.direction):
                    return self.fail(
                        response, 'Request already pending',
                        self.pending['request_id'],
                        self.pending['epoch'])
                return self.fail(
                    response, 'BUSY: another area request is pending')

            if self.solo_mode:
                return self.solo_request(request, response)

            if (request.area_id in self.peer_holds or
                    request.area_id in self.remote_grants):
                return self.fail(
                    response,
                    'BUSY: this entrance is held or reserved for the peer')

            if self.own_plan_entry(request.area_id) is not None:
                # Give the peer's plan time to arrive so both robots rank
                # the door from the same two plans.
                if (time.monotonic() - self.plan_declared_at <
                        self.plan_settle):
                    return self.fail(
                        response,
                        'BUSY: ORDER - the route plan is still being '
                        'agreed with the peer')

                if self.order_vs_peer(request.area_id) == 'after':
                    return self.fail(
                        response,
                        f'BUSY: ORDER - {self.peer_id} passes '
                        f'{request.area_id} first (agreed at planning '
                        f'time)')

            self.request_counter += 1
            self.epoch_counter = (self.epoch_counter + 1) & 0xFFFFFFFF

            req_id = self.request_counter
            epoch = self.epoch_counter
            request_time = self.now_msg()

            msg = self.make_message(
                self.peer_id,
                request.area_id,
                AreaRequest.REQUEST,
                req_id,
                epoch,
                request.direction,
                request.priority_distance,
                self.robot_id)
            msg.request_time = request_time
            msg.message = 'Entrance reservation request'

            now = time.monotonic()
            self.pending = {
                'area_id': request.area_id,
                'direction': request.direction,
                'distance': float(request.priority_distance),
                'request_id': req_id,
                'epoch': epoch,
                'request_stamp': self.stamp_key(request_time),
                'started': now,
                'stage': 'collecting',
                'peer_ack': False,
                'ack_received': 0.0,
                'denied': False,
                'message': msg,
                'last_sent': now,
                'grant_started': 0.0,
                'last_grant_sent': 0.0
            }

            self.request_pub.publish(msg)
            self.publish_state()

            response.accepted = False
            response.message = (
                'Request submitted; waiting for peer ACK and confirmation')
            response.request_id = req_id
            response.reservation_epoch = epoch

            return response

    # ---------------------------------------------------------------
    # Protocol processing and arbitration
    # ---------------------------------------------------------------

    def process_protocol(self):
        with self.lock:
            now = time.monotonic()

            self.process_inbound_requests(now)
            self.process_local_request(now)
            self.purge_inbound(now)

    def purge_inbound(self, now):
        for key in list(self.inbound_requests):
            entry = self.inbound_requests[key]
            if now - entry['received'] > self.inbound_ttl:
                del self.inbound_requests[key]

        for key in list(self.released_keys):
            if now - self.released_keys[key] > 30.0:
                del self.released_keys[key]

    def process_inbound_requests(self, now):
        entries = sorted(
            self.inbound_requests.items(),
            key=lambda item: item[1]['received'])

        for key, entry in entries:
            if entry['response'] is not None:
                continue

            msg = entry['message']

            # Wait so that near-simultaneous requests are arbitrated
            # together rather than first-come by message latency.
            if now - entry['received'] < self.collection_window:
                continue

            def deny(text):
                self.publish_response(msg, AreaRequest.DENY, text)
                entry['response'] = AreaRequest.DENY

            area = msg.area_id

            if self.availability != CoordinationState.ACTIVE:
                deny('Coordinator unavailable')
                continue

            # The agreed order says this robot passes this door first.
            if self.order_vs_peer(area) == 'first':
                deny('Order: this robot passes this entrance first')
                continue

            # Locks are per entrance: only the SAME entrance conflicts.
            if self.has_reservation and self.reserved_area == area:
                deny('Entrance unavailable: local reservation active')
                continue

            if area in self.remote_grants:
                deny('Entrance already reserved for peer')
                continue

            p = self.pending
            if p is not None and p['area_id'] == area:
                # Already further along: cannot be overtaken.
                if p['stage'] == 'awaiting_confirm':
                    deny('Local request already granted')
                    continue

                own_key = self.own_priority_key(p)
                incoming_key = self.peer_priority_key(msg)

                if own_key < incoming_key:
                    deny('Local request has higher priority')
                    continue

                # Incoming request wins: yield, then acknowledge it.
                self.end_pending('yielded to peer request', notify=True)

            # The peer negotiates one request at a time, so a hold left
            # from an older request of the peer is stale.
            for held_area, hold in list(self.peer_holds.items()):
                if not self.same_ids(
                        hold, msg.robot_id, msg.request_id, msg.epoch):
                    del self.peer_holds[held_area]

            # Create the temporary hold BEFORE sending ACK.
            self.peer_holds[msg.area_id] = {
                'robot_id': msg.robot_id,
                'request_id': msg.request_id,
                'epoch': msg.epoch,
                'direction': msg.direction,
                'created': now
            }

            self.publish_response(
                msg, AreaRequest.ACK,
                'Peer hold created; request acknowledged')

            entry['response'] = AreaRequest.ACK
            self.publish_state()

    def process_local_request(self, now):
        p = self.pending

        if p is None:
            return

        if p['stage'] == 'awaiting_confirm':
            # Never abandon a transaction after GRANT on a timer: the peer
            # may already have recorded it. reconcile() ends it safely if
            # the peer reports that it no longer holds the entrance.
            if now - p['last_grant_sent'] >= self.request_resend:
                self.send_grant(p)
            return

        # ---- collecting stage ----

        if p['denied']:
            self.end_pending('denied by peer', notify=False)
            return

        if now - p['started'] > self.request_timeout:
            self.end_pending('timed out before grant', notify=True)
            return

        if not p['peer_ack']:
            if now - p['last_sent'] >= self.request_resend:
                self.request_pub.publish(p['message'])
                p['last_sent'] = now
            return

        if now - p['ack_received'] < self.collection_window:
            return

        # Defensive: a competing peer request still being arbitrated.
        own_key = self.own_priority_key(p)
        for entry in self.inbound_requests.values():
            if entry['response'] is not None:
                continue
            msg = entry['message']
            if msg.robot_id != self.peer_id:
                continue
            if msg.area_id != p['area_id']:
                continue
            if self.peer_priority_key(msg) < own_key:
                self.end_pending(
                    'yielded to a better competing request', notify=True)
                return

        # Defensive: this entrance must not be held for the peer.
        if (p['area_id'] in self.peer_holds or
                p['area_id'] in self.remote_grants):
            self.end_pending(
                'entrance became held for the peer', notify=True)
            return

        p['stage'] = 'awaiting_confirm'
        p['grant_started'] = now
        p['last_grant_sent'] = 0.0

        self.send_grant(p)
        self.publish_state()

    def send_grant(self, pending):
        grant = self.make_message(
            self.peer_id,
            pending['area_id'],
            AreaRequest.GRANT,
            pending['request_id'],
            pending['epoch'],
            pending['direction'],
            pending['distance'],
            self.robot_id)

        grant.message = 'Grant issued; awaiting peer CONFIRM'
        self.request_pub.publish(grant)

        pending['last_grant_sent'] = time.monotonic()

    # ---------------------------------------------------------------
    # Release service
    # ---------------------------------------------------------------

    def release_reservation(self, text, passed=True):
        area = self.reserved_area
        self.send_release(
            self.reserved_area,
            self.reservation_id,
            self.reservation_epoch,
            self.reservation_direction,
            text)

        self.has_reservation = False
        self.reserved_area = ''
        self.reservation_id = 0
        self.reservation_epoch = 0

        # A normal release means the robot has passed the door.
        if passed:
            self.plan_door_passed(area)

        self.get_logger().info('Local reservation released')
        self.publish_state()

    def release_service(self, request, response):
        with self.lock:
            matches_reservation = (
                self.has_reservation and
                request.area_id == self.reserved_area and
                request.request_id == self.reservation_id and
                request.reservation_epoch == self.reservation_epoch
            )

            if request.abort:
                p = self.pending
                matches_pending = (
                    p is not None and
                    request.area_id == p['area_id'] and
                    request.request_id == p['request_id'] and
                    request.reservation_epoch == p['epoch']
                )

                if matches_pending:
                    if p['stage'] != 'collecting':
                        response.accepted = False
                        response.message = (
                            'BUSY: handshake in progress; retry later')
                        return response

                    self.end_pending('aborted by caller', notify=True)
                    response.accepted = True
                    response.message = 'Pending request aborted'
                    return response

                if matches_reservation:
                    if not request.footprint_clear:
                        response.accepted = False
                        response.message = (
                            'Abort rejected: footprint not clear')
                        return response

                    self.release_reservation('Reservation aborted', passed=False)
                    response.accepted = True
                    response.message = 'Reservation aborted and released'
                    return response

                if (request.request_id != 0 and
                        request.request_id <= self.ended_request_id):
                    response.accepted = True
                    response.message = 'Request already ended'
                    return response

                response.accepted = False
                response.message = 'No matching request or reservation'
                return response

            if not (matches_reservation and request.footprint_clear):
                response.accepted = False
                response.message = (
                    'Release rejected: reservation mismatch or '
                    'footprint not clear')
                return response

            self.release_reservation('Footprint confirmed clear')

            response.accepted = True
            response.message = 'Reservation release published'
            return response


def main(args=None):
    rclpy.init(args=args)

    node = CoordinatorNode()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()