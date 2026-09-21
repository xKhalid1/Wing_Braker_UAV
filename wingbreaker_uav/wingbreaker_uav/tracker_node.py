"""Intruder tracker — keeps the turret camera + laser pointed at the target.

Subscribes to detections + vehicle_status and publishes:
  * /<gz_model>/command/turret_yaw   (std_msgs/Float64, bridged to GZ Double)
  * /<gz_model>/command/turret_pitch (std_msgs/Float64, bridged to GZ Double)
  * /laser/active                    (std_msgs/Bool — laser pointer state)
  * /tracker/bearing                 (std_msgs/Float32 — yaw facing the target)
  * /tracker/turret_yaw|pitch        (std_msgs/Float32 — aimed angles, rad)

Target source depends on the mission state: while PATROL the turret follows
any detection (search), but once the brain is LOCK/DECISION/ENGAGE it aims
only at /locked_target — the one drone the mission is chasing — so it cannot
snap to a different drone. Short detection dropouts hold the last aim
(track_timeout_s); only a longer drought recenters the turret.
  * /tracker/turret_yaw              (std_msgs/Float32, radians — aimed yaw)
  * /tracker/turret_pitch            (std_msgs/Float32, radians — aimed pitch)

How it aims: each detection carries the target bearing (detector._estimate_gps,
which already folds in the turret's own yaw). The turret yaw joint rotates
about +Z (positive = CCW = look left), so the command is
-(bearing - heading) wrapped to [-pi, pi]. Pitch comes from the detection's
vertical pixel offset (roi) vs the image height: level-flight pinhole approx.

Note: the pod visual and IR illuminator live on turret_payload; the sensors
sit at x=0.055 with the visual box front at x=0.09 — inside the 0.05 near
clip, so no self-occlusion. Keep new visuals behind the sensor plane.

When no fresh detection (< track_timeout_s) the turret recenters (0, 0) and
the laser goes dark so the sim doesn't paint a beam at nothing.

Gains are clamped (±max_yaw_rad/±max_pitch_rad) and rate-limited by the
10 Hz timer — cheap and smooth, no extra Gazebo plugins required.
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64

from wingbreaker_interfaces.msg import (
    IntruderDetection,
    MissionState,
    VehicleStatus,
)


def _wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class TrackerNode(Node):

    def __init__(self):
        super().__init__('tracker_node')
        self.declare_parameter('gz_model', 'zam_uav_v2_0')
        # Hold the last aim through short detection dropouts (a 1-2 s gap must
        # not recenter the turret); recenter only after this long.
        self.declare_parameter('track_timeout_s', 8.0)
        self.declare_parameter('max_yaw_rad', 2.0)
        self.declare_parameter('max_pitch_rad', 0.6)
        self.declare_parameter('image_height_px', 720.0)
        self.declare_parameter('vfov_deg', 63.0)
        self.declare_parameter('min_confidence', 0.50)
        self.declare_parameter('yaw_deadband_deg', 1.0)
        self.declare_parameter('lerp', 0.12)

        gz_model = str(self.get_parameter('gz_model').value)
        self.timeout = float(self.get_parameter('track_timeout_s').value)
        self.max_yaw = float(self.get_parameter('max_yaw_rad').value)
        self.max_pitch = float(self.get_parameter('max_pitch_rad').value)
        self.img_h = float(self.get_parameter('image_height_px').value)
        self.vfov = math.radians(float(self.get_parameter('vfov_deg').value))
        self.min_conf = float(self.get_parameter('min_confidence').value)
        self.yaw_deadband = math.radians(
            float(self.get_parameter('yaw_deadband_deg').value))
        self.lerp = float(self.get_parameter('lerp').value)

        self.latest = None
        self.latest_stamp = 0.0
        self.locked = None
        self.locked_stamp = 0.0
        self.state = None
        self.status = None

        self.yaw_pub = self.create_publisher(
            Float64, f'/model/{gz_model}/command/turret_yaw', 10)
        self.pitch_pub = self.create_publisher(
            Float64, f'/model/{gz_model}/command/turret_pitch', 10)
        self.laser_pub = self.create_publisher(Bool, '/laser/active', 10)
        self.bearing_pub = self.create_publisher(
            Float32, '/tracker/bearing', 10)
        self.aim_yaw_pub = self.create_publisher(
            Float32, '/tracker/turret_yaw', 10)
        self.aim_pitch_pub = self.create_publisher(
            Float32, '/tracker/turret_pitch', 10)

        self.create_subscription(
            IntruderDetection, 'detections', self._on_det, 10)
        # While the mission is locked, aim ONLY at the target the brain is
        # chasing, so the turret cannot snap to a different drone.
        self.create_subscription(
            IntruderDetection, 'locked_target', self._on_locked, 10)
        self.create_subscription(
            MissionState, 'mission_state', self._on_state, 10)
        self.create_subscription(
            VehicleStatus, 'vehicle_status', self._on_status, 10)
        self.create_timer(0.1, self._tick)

        self._yaw = 0.0
        self._pitch = 0.0
        self.get_logger().info(
            'Tracker online — aiming turret %s at intruders' % gz_model)

    def _on_det(self, msg):
        self.latest = msg
        self.latest_stamp = self.get_clock().now().nanoseconds / 1e9

    def _on_locked(self, msg):
        self.locked = msg
        self.locked_stamp = self.get_clock().now().nanoseconds / 1e9

    def _on_state(self, msg):
        self.state = msg.state

    def _search_mode(self):
        return self.state not in (MissionState.LOCK, MissionState.DECISION,
                                  MissionState.ENGAGE)

    def _on_status(self, msg):
        self.status = msg

    def _tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if self._search_mode():
            det, stamp = self.latest, self.latest_stamp
        else:
            # Locked: aim ONLY at the mission's target, so a different drone
            # can never pull the turret off it. Short dropouts just hold aim.
            det, stamp = self.locked, self.locked_stamp
        fresh = det is not None and (now - stamp) < self.timeout
        if not fresh:
            self._publish(0.0, 0.0, False, -1.0)
            return

        # Confidence gate: ignore weak/noisy boxes instead of whipping the
        # turret after them (night YOLO fires scattered low-conf boxes).
        if float(getattr(det, 'confidence', 0.0)) < self.min_conf:
            return  # hold last aim; timeout recenters if drought persists
        heading = float(self.status.heading_deg) if self.status else 0.0
        bearing = float(getattr(det, 'bearing_deg', -1.0))
        if bearing < 0:  # old-bag / sim detection without bearing
            bearing = heading
        # Turret mount looks forward through a pi yaw; rotate opposite the
        # bearing error so the camera (and co-mounted laser) swings onto it.
        # Deadband: hold still for small errors instead of jittering.
        yaw_err = _wrap_pi(math.radians(bearing - heading))
        if abs(yaw_err) < self.yaw_deadband:
            yaw_cmd = self._yaw
        else:
            yaw_cmd = max(-self.max_yaw, min(self.max_yaw, -yaw_err))

        # Pitch from vertical ROI offset (pinhole approx, level flight).
        # Deadband: ignore near-center offsets so the turret settles instead
        # of whipping after every noisy box.
        roi = getattr(det, 'roi', None)
        if roi and self.img_h > 0:
            cy = float(roi.y_offset) + float(roi.height) / 2.0
            ny = (cy / self.img_h - 0.5) * 2.0
            if abs(ny) < 0.03:
                pitch_cmd = self._pitch
            else:
                pitch_cmd = max(-self.max_pitch, min(
                    self.max_pitch, math.atan(ny * math.tan(self.vfov / 2.0))))
        else:
            pitch_cmd = 0.0

        # Slow lerp at 10 Hz: the airframe swings the view faster than the
        # turret needs to react; chasing every box whips the image.
        self._yaw += self.lerp * (yaw_cmd - self._yaw)
        self._pitch += self.lerp * (pitch_cmd - self._pitch)
        self._publish(self._yaw, self._pitch, True, bearing)

    def _publish(self, yaw, pitch, laser_on, bearing):
        y, p, b, l = Float64(), Float64(), Float32(), Bool()
        y.data, p.data, b.data, l.data = float(yaw), float(pitch), \
            float(bearing), bool(laser_on)
        ay, ap = Float32(), Float32()
        ay.data, ap.data = float(yaw), float(pitch)
        self.yaw_pub.publish(y)
        self.pitch_pub.publish(p)
        self.bearing_pub.publish(b)
        self.laser_pub.publish(l)
        self.aim_yaw_pub.publish(ay)
        self.aim_pitch_pub.publish(ap)


def main(args=None):
    rclpy.init(args=args)
    node = TrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
