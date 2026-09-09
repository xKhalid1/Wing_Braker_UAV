"""Intruder tracker — keeps the gimbal camera + laser pointed at the target.

Subscribes to detections + vehicle_status and publishes:
  * /<gz_model>/command/gimbal_yaw   (std_msgs/Float64, bridged to GZ Double)
  * /<gz_model>/command/gimbal_pitch (std_msgs/Float64, bridged to GZ Double)
  * /laser/active                    (std_msgs/Bool — laser pointer state)
  * /tracker/bearing                 (std_msgs/Float32 — yaw facing the target)

How it aims: each detection carries the bearing from the ownship nose
(detector._estimate_gps). The gimbal yaw joint rotates about Z, so the yaw
command = -(bearing - heading) wrapped to [-pi, pi] (mount is yawed pi to
look forward — see model.sdf). Pitch comes from the detection's vertical
pixel offset (roi) vs the image height: level-flight pinhole approx.

When no fresh detection (< track_timeout_s) the gimbal recenters (0, 0) and
the laser goes dark so the sim doesn't paint a beam at nothing.

Gains are clamped (±max_yaw_rad/±max_pitch_rad) and rate-limited by the
10 Hz timer — cheap and smooth, no extra Gazebo plugins required.
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64

from wingbreaker_interfaces.msg import IntruderDetection, VehicleStatus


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
        self.declare_parameter('track_timeout_s', 3.0)
        self.declare_parameter('max_yaw_rad', 1.2)
        self.declare_parameter('max_pitch_rad', 0.6)
        self.declare_parameter('image_height_px', 720.0)
        self.declare_parameter('vfov_deg', 63.0)
        self.declare_parameter('min_confidence', 0.50)
        self.declare_parameter('yaw_deadband_deg', 3.0)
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
        self.status = None

        self.yaw_pub = self.create_publisher(
            Float64, f'/model/{gz_model}/command/gimbal_yaw', 10)
        self.pitch_pub = self.create_publisher(
            Float64, f'/model/{gz_model}/command/gimbal_pitch', 10)
        self.laser_pub = self.create_publisher(Bool, '/laser/active', 10)
        self.bearing_pub = self.create_publisher(
            Float32, '/tracker/bearing', 10)

        self.create_subscription(
            IntruderDetection, 'detections', self._on_det, 10)
        self.create_subscription(
            VehicleStatus, 'vehicle_status', self._on_status, 10)
        self.create_timer(0.1, self._tick)

        self._yaw = 0.0
        self._pitch = 0.0
        self.get_logger().info(
            'Tracker online — aiming gimbal %s at intruders' % gz_model)

    def _on_det(self, msg):
        self.latest = msg
        self.latest_stamp = self.get_clock().now().nanoseconds / 1e9

    def _on_status(self, msg):
        self.status = msg

    def _tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        fresh = (self.latest is not None
                 and (now - self.latest_stamp) < self.timeout)
        if not fresh:
            self._publish(0.0, 0.0, False, -1.0)
            return

        det = self.latest
        # Confidence gate: ignore weak/noisy boxes instead of whipping the
        # gimbal after them (night YOLO fires scattered low-conf boxes).
        if float(getattr(det, 'confidence', 0.0)) < self.min_conf:
            return  # hold last aim; timeout recenters if drought persists
        heading = float(self.status.heading_deg) if self.status else 0.0
        bearing = float(getattr(det, 'bearing_deg', -1.0))
        if bearing < 0:  # old-bag / sim detection without bearing
            bearing = heading
        # Gimbal mount looks forward through a pi yaw; rotate opposite the
        # bearing error so the camera (and co-mounted laser) swings onto it.
        # Deadband: hold still for small errors instead of jittering.
        yaw_err = _wrap_pi(math.radians(bearing - heading))
        if abs(yaw_err) < self.yaw_deadband:
            yaw_cmd = self._yaw
        else:
            yaw_cmd = max(-self.max_yaw, min(self.max_yaw, -yaw_err))

        # Pitch from vertical ROI offset (pinhole approx, level flight).
        # Deadband: ignore near-center offsets so the gimbal settles instead
        # of whipping after every noisy box.
        roi = getattr(det, 'roi', None)
        if roi and self.img_h > 0:
            cy = float(roi.y_offset) + float(roi.height) / 2.0
            ny = (cy / self.img_h - 0.5) * 2.0
            if abs(ny) < 0.08:
                pitch_cmd = self._pitch
            else:
                pitch_cmd = max(-self.max_pitch, min(
                    self.max_pitch, math.atan(ny * math.tan(self.vfov / 2.0))))
        else:
            pitch_cmd = 0.0

        # Slow lerp at 10 Hz: the airframe swings the view faster than the
        # gimbal needs to react; chasing every box whips the image.
        self._yaw += self.lerp * (yaw_cmd - self._yaw)
        self._pitch += self.lerp * (pitch_cmd - self._pitch)
        self._publish(self._yaw, self._pitch, True, bearing)

    def _publish(self, yaw, pitch, laser_on, bearing):
        y, p, b, l = Float64(), Float64(), Float32(), Bool()
        y.data, p.data, b.data, l.data = float(yaw), float(pitch), \
            float(bearing), bool(laser_on)
        self.yaw_pub.publish(y)
        self.pitch_pub.publish(p)
        self.bearing_pub.publish(b)
        self.laser_pub.publish(l)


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
