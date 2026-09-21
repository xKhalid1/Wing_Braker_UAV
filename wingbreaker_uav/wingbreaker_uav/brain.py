"""Interceptor mission supervisor (brain).

State machine:
    IDLE -> CONNECTING -> PATROL -> LOCK -> DECISION -> ENGAGE -> REPORT -> PATROL
                                                                    \
                                     (denied / timeout) -------->----^

* PATROL      : cycles configured waypoints via the fly_to_gps action.
* LOCK        : intruder detected above threshold - abandon patrol, fly to a
                rendezvous point on a standoff circle around the estimated
                intruder position, then orbit that circle at the standoff
                radius. The nose-mounted turret (not the nose) keeps the
                intruder in frame.
* DECISION    : waits for interception approval (human via /request_interception,
                LLM via the separate intercept_llm node, or auto mode).
* ENGAGE      : calls the engagement node's /fire service.
* REPORT      : publishes InterceptReport, cools down, resumes patrol.

No goal is ever sent to the intruder's own position: a fixed-wing would fly
through it. LOCK/DECISION goals are rendezvous/orbit points on the standoff
circle, flown on a tangent heading.

Approval modes (`approval_mode` param):
    auto  - engage immediately after lock (no approval step)
    human - wait for a /request_interception call with approve=true
    llm   - wait for the intercept_llm node to decide (same service)
"""

import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from wingbreaker_interfaces.action import FlyToGPS
from wingbreaker_interfaces.msg import (
    InterceptReport,
    IntruderDetection,
    MissionState,
    VehicleStatus,
)
from wingbreaker_interfaces.srv import RequestInterception


class Brain(Node):

    def __init__(self):
        super().__init__('brain')
        self.cb = ReentrantCallbackGroup()

        # ---- parameters ----
        # Fixed circular orbit (replaces random waypoint patrol). Centre is
        # the runway location; radius and point count define the path.
        # Orbit centre (lat/lon) - matches runway at gz (37, 18).
        self.declare_parameter('orbit_center_lat', 47.398133)
        self.declare_parameter('orbit_center_lon', 8.546657)
        self.declare_parameter('patrol_alt', 65.0)
        self.declare_parameter('detection_conf_threshold', 0.85)
        self.declare_parameter('orbit_radius_m', 40.0)
        self.declare_parameter('orbit_points', 12)
        self.declare_parameter('standoff_radius_m', 100.0)
        self.declare_parameter('detection_debounce', 2)
        # A fixed-wing L1 loiter cannot converge inside a small arrival radius,
        # so orbit goals are streamed on a cadence instead of waited on.
        self.declare_parameter('orbit_step_s', 4.0)
        self.declare_parameter('lock_timeout_s', 25.0)
        # Target binding: after LOCK the mission never switches to another
        # drone. A detection is accepted as an update only if it is within
        # `associate_radius_m` (+ growth per second since the last accepted
        # update, so a moving drone can be re-acquired after a dropout).
        self.declare_parameter('associate_radius_m', 60.0)
        self.declare_parameter('assoc_growth_mps', 5.0)
        self.declare_parameter('associate_min_conf', 0.4)
        self.declare_parameter('target_lost_s', 8.0)
        self.declare_parameter('target_alpha', 0.4)
        self.declare_parameter('decision_timeout_s', 30.0)
        self.declare_parameter('cooldown_s', 10.0)
        self.declare_parameter('approval_mode', 'human')

        # Generate fixed circular orbit waypoints around the centre.
        # Replaces the random waypoint patrol with a deterministic loop.
        self.orbit_center_lat = float(self.get_parameter('orbit_center_lat').value)
        self.orbit_center_lon = float(self.get_parameter('orbit_center_lon').value)
        self.orbit_radius = float(self.get_parameter('orbit_radius_m').value)
        self.orbit_points = int(self.get_parameter('orbit_points').value)
        self.standoff_radius = float(
            self.get_parameter('standoff_radius_m').value)
        self.detect_debounce = int(
            self.get_parameter('detection_debounce').value)
        self.orbit_step_s = float(self.get_parameter('orbit_step_s').value)
        self.lock_timeout_s = float(self.get_parameter('lock_timeout_s').value)
        self.assoc_radius = float(
            self.get_parameter('associate_radius_m').value)
        self.assoc_growth = float(
            self.get_parameter('assoc_growth_mps').value)
        self.assoc_min_conf = float(
            self.get_parameter('associate_min_conf').value)
        self.target_lost_s = float(
            self.get_parameter('target_lost_s').value)
        self.target_alpha = float(
            self.get_parameter('target_alpha').value)
        self.waypoints = self._generate_orbit_waypoints(
            self.orbit_center_lat, self.orbit_center_lon,
            self.orbit_radius, self.orbit_points)
        self.patrol_alt = float(self.get_parameter('patrol_alt').value)
        self.conf_threshold = float(
            self.get_parameter('detection_conf_threshold').value)
        self.decision_timeout = float(
            self.get_parameter('decision_timeout_s').value)
        self.cooldown_s = float(self.get_parameter('cooldown_s').value)
        self.approval_mode = str(self.get_parameter('approval_mode').value)

        # ---- state ----
        self.state = MissionState.IDLE
        self.detail = 'starting'
        self.current_wp = 0
        self.busy = False
        self.safe_to_fly = True
        self.vehicle_status = None
        self.target = None             # dict(lat, lon, alt, conf)
        self.approval_result = None    # bool | None
        self.decision_deadline = None
        self.cooldown_until = 0.0
        self.orbit_idx = 0
        self._detect_streak = 0
        self._goal_sent_at = 0.0
        self._goal_id = 0
        # wall time of the last accepted (consistent) target update
        self._last_accepted = 0.0
        self._lock = threading.Lock()

        # ---- IO ----
        self.fly_client = ActionClient(
            self, FlyToGPS, 'fly_to_gps', callback_group=self.cb)
        self.fire_client = self.create_client(
            Trigger, 'fire', callback_group=self.cb)

        self.pub_state = self.create_publisher(
            MissionState, 'mission_state', 10)
        self.pub_report = self.create_publisher(
            InterceptReport, 'intercept_reports', 10)
        # The single target the mission is chasing: the tracker aims from this
        # (never from raw /detections), so the turret cannot snap to another
        # drone while locked.
        self.pub_locked = self.create_publisher(
            IntruderDetection, 'locked_target', 10)

        self.create_subscription(
            IntruderDetection, 'detections', self.on_detection, 10,
            callback_group=self.cb)
        self.create_subscription(
            VehicleStatus, 'vehicle_status', self.on_status, 10,
            callback_group=self.cb)
        self.create_subscription(
            Bool, 'safe_to_fly', self.on_safety, 10, callback_group=self.cb)

        self.auth_srv = self.create_service(
            RequestInterception, 'request_interception',
            self.on_request_interception, callback_group=self.cb)

        self.tick_timer = self.create_timer(
            1.0, self.tick, callback_group=self.cb)
        self._set_state(MissionState.IDLE, 'waiting to start')

    # ---------- state helper ----------
    def _set_state(self, state, detail=''):
        with self._lock:
            self.state = state
            self.detail = detail
        msg = MissionState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = state
        msg.detail = detail
        self.pub_state.publish(msg)
        names = {MissionState.IDLE: 'IDLE', MissionState.CONNECTING: 'CONNECTING',
                 MissionState.PATROL: 'PATROL', MissionState.LOCK: 'LOCK',
                 MissionState.DECISION: 'DECISION', MissionState.ENGAGE: 'ENGAGE',
                 MissionState.REPORT: 'REPORT', MissionState.ERROR: 'ERROR'}
        self.get_logger().info('STATE: %s (%s)' % (names.get(state, state),
                                                   detail))

    # ---------- subscriptions ----------
    def on_safety(self, msg):
        self.safe_to_fly = msg.data

    def on_status(self, msg):
        self.vehicle_status = msg

    def on_detection(self, msg):
        # Track a moving intruder while locked: refresh the target estimate
        # in LOCK/DECISION so the turret + laser follow it.
        if self.state in (MissionState.LOCK, MissionState.DECISION):
            # Bound to one target: only detections consistent with the locked
            # drone update it. Anything else is ignored (never switch).
            self._maybe_update_target(msg)
            return
        if self.state != MissionState.PATROL:
            self._detect_streak = 0
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if now < self.cooldown_until:
            self._detect_streak = 0
            return
        if not self.safe_to_fly:
            self._detect_streak = 0
            self.get_logger().warn('Intruder seen but battery LOW - not chasing')
            return
        st = self.vehicle_status
        if not (st and st.connected and st.airborne):
            self._detect_streak = 0
            return      # still taking off - next detection will re-trigger
        if msg.confidence < self.conf_threshold:
            self._detect_streak = 0
            return
        self._detect_streak += 1
        if self._detect_streak < self.detect_debounce:
            return
        self._detect_streak = 0
        self.target = self._target_from_msg(msg)
        self._last_accepted = self.get_clock().now().nanoseconds / 1e9
        self.pub_locked.publish(msg)
        bearing = self.target.get('bearing', -1.0)
        laser = ' LASER %.0fm' % self.target['range'] if self.target.get(
            'laser') else ''
        self.get_logger().warn(
            '>>> INTRUDER conf=%.2f bearing=%.0f%s - PAUSING mission, '
            'TRACKING intruder' % (msg.confidence, bearing, laser))
        # PAUSE the patrol mission: cancel the in-flight waypoint goal so
        # the fixed-wing stops transiting and loiters while we face/track.
        self._cancel_current_goal()
        self.orbit_idx = 0
        self.busy = False
        self._set_state(MissionState.LOCK,
                        'paused patrol, orbiting intruder at standoff')

    @staticmethod
    def _target_from_msg(msg):
        return {'lat': msg.latitude, 'lon': msg.longitude,
                'alt': msg.altitude, 'conf': msg.confidence,
                'bearing': float(getattr(msg, 'bearing_deg', -1.0)),
                'range': float(getattr(msg, 'range_m', -1.0)),
                'laser': bool(getattr(msg, 'laser_locked', False))}

    @staticmethod
    def _distance_m(lat1, lon1, lat2, lon2):
        dlat = math.radians(lat2 - lat1)
        dlon = (math.radians(lon2 - lon1)
                * math.cos(math.radians((lat1 + lat2) / 2.0)))
        return 6371000.0 * math.sqrt(dlat * dlat + dlon * dlon)

    def _maybe_update_target(self, msg):
        """Update the locked target only from a consistent detection.

        The mission never switches to a different drone once locked: a
        detection further than the association gate (which grows with the time
        since the last accepted update, so a moving drone can be re-acquired
        after a short dropout) is ignored. Ignored detections neither retarget
        nor reset the lost watchdog.
        """
        t = self.target
        if t is None:
            return
        if float(msg.confidence) < self.assoc_min_conf:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        dt = max(0.0, now - self._last_accepted)
        gate = self.assoc_radius + self.assoc_growth * dt
        d = self._distance_m(t['lat'], t['lon'],
                             msg.latitude, msg.longitude)
        if d > gate:
            self.get_logger().info(
                'Detected intruder %.0fm from locked target (gate %.0fm) - '
                'ignoring, not switching' % (d, gate))
            return
        a = self.target_alpha
        self.target = {
            'lat': t['lat'] + a * (msg.latitude - t['lat']),
            'lon': t['lon'] + a * (msg.longitude - t['lon']),
            'alt': t['alt'] + a * (msg.altitude - t['alt']),
            'conf': float(msg.confidence),
            'bearing': float(getattr(msg, 'bearing_deg', -1.0)),
            'range': float(getattr(msg, 'range_m', -1.0)),
            'laser': bool(getattr(msg, 'laser_locked', False)),
        }
        self._last_accepted = now
        self.pub_locked.publish(msg)

    # ---------- approval service ----------
    def on_request_interception(self, request, response):
        if self.state != MissionState.DECISION:
            response.success = False
            response.message = 'not in DECISION state (state=%d)' % self.state
            return response
        # Optional mode switch: "auto" engages now AND skips the approval
        # step for all future locks until the node restarts.
        if getattr(request, 'mode', '') == 'auto':
            self.approval_mode = 'auto'
            self.get_logger().warn(
                '*** APPROVAL MODE switched to AUTO by %s ***'
                % (request.approver or 'unknown'))
        self.approval_result = bool(request.approve)
        self.approved_by = request.approver or 'unknown'
        response.success = True
        response.message = ('approved' if request.approve else 'denied')
        self.get_logger().warn(
            '*** INTERCEPTION %s by %s ***'
            % (response.message.upper(), self.approved_by))
        return response

    # ---------- main tick ----------
    def tick(self):
        st = self.state
        if st == MissionState.IDLE:
            if self.vehicle_status and self.vehicle_status.connected:
                self._set_state(MissionState.PATROL, 'vehicle connected')
            else:
                self._set_state(MissionState.CONNECTING, 'connecting...')
            return
        if st == MissionState.CONNECTING:
            if self.vehicle_status and self.vehicle_status.connected:
                self._set_state(MissionState.PATROL, 'connected')
            return
        if st in (MissionState.LOCK, MissionState.DECISION):
            # Lost watchdog: only ACCEPTED detections count, so an unrelated
            # drone firing repeatedly cannot keep a dead lock alive.
            now = self.get_clock().now().nanoseconds / 1e9
            if (now - self._last_accepted) > self.target_lost_s:
                self.get_logger().warn(
                    'Locked target lost (no consistent detection for %.0fs)'
                    % self.target_lost_s)
                self._finish_report(detected=True, intercepted=False,
                                    approved_by='none', message='target lost')
                return
        if st == MissionState.PATROL:
            self._tick_patrol()
        elif st == MissionState.LOCK:
            self._tick_lock()
        elif st == MissionState.DECISION:
            self._tick_decision()
        elif st == MissionState.REPORT:
            now = self.get_clock().now().nanoseconds / 1e9
            if now >= self.cooldown_until:
                self.busy = False
                self.target = None
                self._set_state(MissionState.PATROL, 'resuming patrol')

    # ---------- PATROL ----------
    def _generate_orbit_waypoints(self, lat0, lon0, radius_m, n_points):
        """Generate a closed polygon of lat/lon waypoints around a centre.

        Uses a local-tangent approximation (1 deg lat ~ 111111 m,
        1 deg lon ~ 111111 * cos(lat) m) which is fine for radii < ~1 km.
        """
        dlat_per_m = 1.0 / 111111.0
        dlon_per_m = 1.0 / (111111.0 * math.cos(math.radians(lat0)))
        pts = []
        for i in range(n_points):
            theta = 2.0 * math.pi * i / n_points
            dx = radius_m * math.cos(theta)
            dy = radius_m * math.sin(theta)
            pts.append((lat0 + dy * dlat_per_m,
                        lon0 + dx * dlon_per_m))
        return pts

    def _tick_patrol(self):
        if self.busy or not self.fly_client.wait_for_server(timeout_sec=0.1):
            return
        lat, lon = self.waypoints[self.current_wp]
        self.get_logger().info('PATROL: flying to waypoint %d' % self.current_wp)
        self._send_goal(lat, lon, self.patrol_alt, on_done=self._on_wp_reached)

    def _on_wp_reached(self, success):
        if success and self.state == MissionState.PATROL:
            self.current_wp = (self.current_wp + 1) % len(self.waypoints)

    # ---------- geometry helpers ----------
    @staticmethod
    def _bearing_deg(lat1, lon1, lat2, lon2):
        """Compass bearing (deg, 0=N, clockwise) from point 1 to point 2."""
        dlat = lat2 - lat1
        dlon = (lon2 - lon1) * math.cos(math.radians((lat1 + lat2) / 2.0))
        return math.degrees(math.atan2(dlon, dlat)) % 360.0

    @staticmethod
    def _destination(lat, lon, bearing_deg, range_m):
        """Point at range_m along a compass bearing (deg)."""
        m_per_deg_lat = 111320.0
        m_per_deg_lon = 111320.0 * math.cos(math.radians(lat))
        br = math.radians(bearing_deg)
        return (lat + range_m * math.cos(br) / m_per_deg_lat,
                lon + range_m * math.sin(br) / m_per_deg_lon)

    @classmethod
    def _tangent_yaw(cls, from_lat, from_lon, tgt_lat, tgt_lon):
        """Heading tangent to a CLOCKWISE orbit (matches the point sequence).

        Never point the nose at the target: a fixed-wing would fly through it.
        """
        return (cls._bearing_deg(from_lat, from_lon, tgt_lat, tgt_lon)
                - 90.0) % 360.0

    # ---------- LOCK (rendezvous on the standoff circle, then orbit) ----------
    def _tick_lock(self):
        if self.target is None:
            return
        st = self.vehicle_status
        if st is None or not st.connected:
            return
        if self.busy:
            # A fixed-wing L1 loiter cannot converge inside a tight arrival
            # radius; if the rendezvous has not completed in time, accept the
            # current position as on-station and start the orbit.
            now = self.get_clock().now().nanoseconds / 1e9
            if (now - self._goal_sent_at) > self.lock_timeout_s:
                self._cancel_current_goal()
                self.busy = False
                self.get_logger().warn(
                    'Lock rendezvous timeout - proceeding to standoff orbit')
                self._on_target_reached(True)
            return
        t = self.target
        # Nearest point on the standoff circle around the intruder: fly the
        # tangent, keep the intruder at standoff, let the turret track it.
        own_to_t = self._bearing_deg(st.latitude_deg, st.longitude_deg,
                                     t['lat'], t['lon'])
        t_to_own = (own_to_t + 180.0) % 360.0
        rv_lat, rv_lon = self._destination(t['lat'], t['lon'], t_to_own,
                                           self.standoff_radius)
        yaw = self._tangent_yaw(rv_lat, rv_lon, t['lat'], t['lon'])
        self._send_goal(rv_lat, rv_lon, self.patrol_alt, yaw=yaw,
                        on_done=lambda ok: self._on_target_reached(ok))

    def _on_target_reached(self, success):
        if self.state != MissionState.LOCK:
            return
        if not success:
            self.get_logger().warn('Lock approach failed - resuming patrol')
            self._finish_report(detected=True, intercepted=False,
                                approved_by='none', message='lock failed')
            return
        # Continue the orbit from the point nearest our current position.
        # Starting at index 0 would fly a chord that can cross the intruder
        # when the rendezvous ended on the far side of the circle.
        self.orbit_idx = self._nearest_orbit_idx()
        if self.approval_mode == 'auto':
            self.approval_result = True
            self.approved_by = 'auto'
            self._set_state(MissionState.ENGAGE, 'auto-approved')
        else:
            self.approval_result = None
            self.decision_deadline = (self.get_clock().now().nanoseconds / 1e9
                                      + self.decision_timeout)
            self._set_state(MissionState.DECISION,
                            'awaiting interception approval (%s)'
                            % self.approval_mode)

    # ---------- DECISION (orbit at standoff while waiting for approval) ----------
    def _orbit_point(self, idx):
        t = self.target
        ang = 2.0 * math.pi * idx / max(1, self.orbit_points)
        dlat = (self.standoff_radius * math.cos(ang)) / 111320.0
        dlon = (self.standoff_radius * math.sin(ang)) / (
            111320.0 * math.cos(math.radians(t['lat'])))
        lat, lon = t['lat'] + dlat, t['lon'] + dlon
        yaw = self._tangent_yaw(lat, lon, t['lat'], t['lon'])
        return lat, lon, self.patrol_alt, yaw

    def _nearest_orbit_idx(self):
        """Index of the orbit point closest to our current position.

        Entering DECISION at index 0 flies a chord that can cross the intruder
        when the rendezvous ended on the far side of the circle; starting at
        the nearest point keeps the orbit tangential and the intruder outside.
        """
        st = self.vehicle_status
        if st is None or self.target is None:
            return 0
        best_i, best_d = 0, None
        for i in range(max(1, self.orbit_points)):
            lat, lon, _alt, _yaw = self._orbit_point(i)
            d = ((lat - st.latitude_deg) ** 2
                 + (lon - st.longitude_deg) ** 2)
            if best_d is None or d < best_d:
                best_i, best_d = i, d
        return best_i

    def _tick_decision(self):
        # approval arrived?
        if self.approval_result is not None:
            approver = getattr(self, 'approved_by', 'unknown')
            if self.approval_result:
                self._set_state(MissionState.ENGAGE, 'approved by %s' % approver)
                ok = self._fire()
                self._finish_report(
                    detected=True, intercepted=ok, approved_by=approver,
                    message='target engaged' if ok else 'fire failed')
            else:
                self._finish_report(detected=True, intercepted=False,
                                    approved_by=approver,
                                    message='interception denied')
            return
        # timeout?
        now = self.get_clock().now().nanoseconds / 1e9
        if now > self.decision_deadline:
            self.get_logger().warn('Decision timeout - aborting engagement')
            self._finish_report(detected=True, intercepted=False,
                                approved_by='timeout', message='timed out')
            return
        # Keep orbiting: a fixed-wing cannot hold a tight arrival radius, so
        # stream one waypoint per orbit_step_s instead of waiting on arrival.
        if not self.fly_client.wait_for_server(timeout_sec=0.1):
            return
        if self.busy:
            if (now - self._goal_sent_at) < self.orbit_step_s:
                return
            self._cancel_current_goal()
            self.busy = False
        lat, lon, alt, yaw = self._orbit_point(self.orbit_idx)
        self.orbit_idx = (self.orbit_idx + 1) % self.orbit_points
        self._send_goal(lat, lon, alt, on_done=None, yaw=yaw)

    # ---------- goal plumbing ----------
    def _cancel_current_goal(self):
        gh = getattr(self, 'current_goal_handle', None)
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception:       # noqa: BLE001
                pass
            self.current_goal_handle = None

    def _send_goal(self, lat, lon, alt, on_done, yaw=float('nan')):
        # Goal id: streamed/superseded goals mean stale results arrive after a
        # newer goal was already sent. Only the newest goal may clear `busy`.
        self._goal_id += 1
        gid = self._goal_id
        self.busy = True
        self._goal_sent_at = self.get_clock().now().nanoseconds / 1e9
        goal = FlyToGPS.Goal()
        goal.latitude = float(lat)
        goal.longitude = float(lon)
        goal.altitude = float(alt)
        try:
            goal.yaw_deg = float(yaw)
        except Exception:  # noqa: BLE001 — old action definition
            pass
        self.fly_client.wait_for_server()
        fut = self.fly_client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._goal_response(f, on_done, gid))

    def _goal_response(self, future, on_done, gid):
        gh = future.result()
        if not gh.accepted:
            if gid == self._goal_id:
                self.busy = False
            if on_done:
                on_done(False)
            return
        if gid == self._goal_id:
            self.current_goal_handle = gh
        res_fut = gh.get_result_async()
        res_fut.add_done_callback(
            lambda f: self._goal_result(f, on_done, gid))

    def _goal_result(self, future, on_done, gid):
        if gid == self._goal_id:
            self.busy = False
            self.current_goal_handle = None
        ok = bool(future.result().result.success)
        if on_done:
            on_done(ok)

    # ---------- ENGAGE + REPORT ----------
    def _fire(self):
        if not self.fire_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn('Engagement node unavailable')
            return False
        fut = self.fire_client.call_async(Trigger.Request())
        deadline = time.time() + 5.0
        while not fut.done() and time.time() < deadline:
            time.sleep(0.1)
        if not fut.done():
            return False
        resp = fut.result()
        if resp is None:
            return False
        self.get_logger().warn('>>> ENGAGEMENT: %s' % resp.message)
        return bool(resp.success)

    def _finish_report(self, detected, intercepted, approved_by, message):
        t = self.target or {}
        rep = InterceptReport()
        rep.header.stamp = self.get_clock().now().to_msg()
        rep.detected = detected
        rep.intercepted = intercepted
        rep.latitude_deg = float(t.get('lat', 0.0))
        rep.longitude_deg = float(t.get('lon', 0.0))
        rep.altitude_m = float(t.get('alt', 0.0))
        rep.detection_confidence = float(t.get('conf', 0.0))
        rep.approved_by = approved_by
        rep.message = message
        self.pub_report.publish(rep)
        self.get_logger().warn(
            'REPORT: detected=%s intercepted=%s by=%s (%.5f, %.5f alt %.0f)'
            % (detected, intercepted, approved_by, rep.latitude_deg,
               rep.longitude_deg, rep.altitude_m))

        if intercepted:
            self._set_state(MissionState.REPORT, 'target engaged')
        else:
            self._set_state(MissionState.REPORT, message)
        self.cooldown_until = (self.get_clock().now().nanoseconds / 1e9
                               + self.cooldown_s)


def main(args=None):
    rclpy.init(args=args)
    node = Brain()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
