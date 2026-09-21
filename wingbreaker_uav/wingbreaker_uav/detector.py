"""Intruder detector node.

Two modes (config-driven):

* Real mode (`use_simulated: false`): subscribes to the turret camera image,
  runs a YOLO model (ultralytics) on frames and converts the strongest
  detection into an estimated GPS position of the intruder.
* Simulated mode (`use_simulated: true`, default while the trained model is
  not yet in place): publishes synthetic intruder positions on a timer so the
  whole chase/approve/report pipeline can be exercised end-to-end.

Pixel -> GPS estimate (real mode):
  The camera is a nose turret whose aimed yaw/pitch the tracker publishes. The
  boresight bearing is the vehicle heading rotated by the turret yaw
  (`boresight = heading - turret_yaw`); the horizontal pixel offset of the
  detection center adds a bearing offset via the camera HFOV. The target is
  then placed along that bearing from the vehicle's own GPS position at the
  LASER-measured slant range when fresh AND the box is near frame center
  (laser_locked=True), otherwise at `assume_range_m`. Elevation is the turret
  pitch (positive = down) plus the detection's vertical pixel offset, and the
  altitude reflects that combined look-down angle scaled by the range, so the
  reported GPS + altitude reflect the true distance.
Night mode (`night_mode: true`): frames are enhanced with CLAHE on the L
  channel + mild gamma before YOLO, and the onboard IR illuminator model
  (see sim/models/zam_uav_v2) lights the scene. Optimized: enhancement runs
  only on the strided inference frames, not on the 30 Hz stream.
"""

import math
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32

try:
    import torch
    # Cap CPU inference threads: leave headroom for the Gazebo renderer and
    # PX4, but this is an 8-vCPU VM so 4 beats the 2-thread laptop cap.
    torch.set_num_threads(4)
except ImportError:
    pass

from wingbreaker_interfaces.msg import IntruderDetection, VehicleStatus


class Detector(Node):

    def __init__(self):
        super().__init__('detector')

        # ---- parameters ----
        def p(name):
            return self.declare_parameter(name)

        self.camera_topic = str(p('camera_topic').value)
        self.model_path = str(p('model_path').value)
        self.conf_threshold = float(p('confidence_threshold').value)
        self.target_classes = [c for c in
                               list(p('target_classes').value or []) if c]
        self.use_simulated = bool(p('use_simulated').value)
        self.sim_interval = float(p('sim_interval_s').value)
        self.sim_base_lat = float(p('sim_base_lat').value)
        self.sim_base_lon = float(p('sim_base_lon').value)
        self.assume_range_m = float(p('assume_range_m').value)
        self.hfov_rad = math.radians(float(p('hfov_deg').value))
        self.vfov_rad = math.radians(float(p('vfov_deg').value))
        self.laser_topic = str(p('laser_topic').value)
        self.laser_timeout_s = float(p('laser_timeout_s').value)
        self.laser_min_m = float(p('laser_min_m').value)
        self.laser_max_use_m = float(p('laser_max_use_m').value)
        self.turret_yaw_topic = str(p('turret_yaw_topic').value)
        self.turret_pitch_topic = str(p('turret_pitch_topic').value)
        self.turret_timeout_s = float(p('turret_timeout_s').value)
        self.laser_center_tol = float(p('laser_center_tol').value)
        self.night_mode = bool(p('night_mode').value)
        self.night_clahe_clip = float(p('night_clahe_clip').value)
        self.frame_stride = int(p('frame_stride').value)

        # ---- state ----
        self.bridge = CvBridge()
        self.vehicle_status = None     # latest VehicleStatus
        self.model = None
        self.infer_device = 'cpu'
        self._frame_count = 0
        self._laser_range = -1.0       # latest valid central-beam range (m)
        self._laser_stamp = 0.0
        self._turret_yaw = 0.0
        self._turret_pitch = 0.0
        self._turret_stamp = 0.0
        self._clahe = None

        # ---- IO ----
        self.status_sub = self.create_subscription(
            VehicleStatus, 'vehicle_status', self._on_status, 10)
        self.pub = self.create_publisher(IntruderDetection, 'detections', 10)
        # Optimized single-beam laser: LaserScan with 1 sample; take the
        # central valid beam. Missing bridge -> range stays -1 (assume_range).
        self.laser_sub = self.create_subscription(
            LaserScan, self.laser_topic, self._on_laser,
            qos_profile_sensor_data)
        self.create_subscription(
            Float32, self.turret_yaw_topic, self._on_turret_yaw, 10)
        self.create_subscription(
            Float32, self.turret_pitch_topic, self._on_turret_pitch, 10)

        if self.use_simulated:
            self.timer = self.create_timer(self.sim_interval, self._scan_sim)
            self.get_logger().warn(
                'Detector in SIMULATED mode - publishing synthetic '
                'intruders every %.0fs' % self.sim_interval)
        else:
            self._load_model()
            self.image_sub = self.create_subscription(
                Image, self.camera_topic, self._on_image,
                qos_profile_sensor_data)
            self.get_logger().info(
                'Detector online - model=%s topic=%s'
                % (self.model_path, self.camera_topic))

    # ---------- helpers ----------
    def _infer_device(self) -> str:
        """Prefer the NVIDIA GPU (Tesla T4 on this VM); fall back to CPU."""
        try:
            import torch
            if torch.cuda.is_available():
                return 'cuda:0'
        except Exception:      # noqa: BLE001
            pass
        return 'cpu'

    def _load_model(self):
        from ultralytics import YOLO
        try:
            self.model = YOLO(self.model_path)
            self.infer_device = self._infer_device()
            if self.infer_device.startswith('cuda'):
                self.model.to(self.infer_device)
            self.get_logger().info(
                'YOLO model loaded: %s on %s'
                % (self.model_path, self.infer_device))
        except Exception as e:      # noqa: BLE001
            self.get_logger().error('Failed to load YOLO model: %s' % e)

    def _on_status(self, msg):
        self.vehicle_status = msg

    def _on_laser(self, msg):
        """Latch the central valid beam of the optimized 1-beam laser."""
        try:
            ranges = list(msg.ranges)
        except Exception:  # noqa: BLE001
            return
        if not ranges:
            return
        # Central beam (single-beam sensor => index 0); ignore inf/nan and
        # anything below the sensor minimum (propwash / own airframe).
        mid = ranges[len(ranges) // 2]
        if mid is None or mid != mid:  # NaN
            return
        if not (self.laser_min_m <= float(mid) <= float(msg.range_max)):
            return
        # Near-sensor-limit returns are unreliable: treat them as no-hit.
        if float(mid) >= self.laser_max_use_m:
            return
        self._laser_range = float(mid)
        self._laser_stamp = time.time()

    def _laser_now(self):
        """Fresh laser range or -1 when stale/absent."""
        if self._laser_range < 0:
            return -1.0
        if (time.time() - self._laser_stamp) > self.laser_timeout_s:
            return -1.0
        return float(self._laser_range)

    def _on_turret_yaw(self, msg):
        self._turret_yaw = float(msg.data)
        self._turret_stamp = time.time()

    def _on_turret_pitch(self, msg):
        self._turret_pitch = float(msg.data)
        self._turret_stamp = time.time()

    def _turret_now(self):
        """Fresh (yaw_deg, pitch_deg) from the tracker, else (0, 0)."""
        if (time.time() - self._turret_stamp) > self.turret_timeout_s:
            return 0.0, 0.0
        return math.degrees(self._turret_yaw), math.degrees(self._turret_pitch)

    def _night_enhance(self, frame):
        """CLAHE (L channel) + mild gamma. Only used on inference frames."""
        if self._clahe is None:
            self._clahe = cv2.createCLAHE(
                clipLimit=self.night_clahe_clip, tileGridSize=(8, 8))
        lab = cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        l = self._clahe.apply(l)
        frame = cv2.cvtColor(cv2.merge((l, a, b)), cv2.COLOR_LAB2BGR)
        # gamma 1.4-ish lift for shadows (LUT = cheap, no per-pixel python)
        gamma = 0.7
        lut = np.array([((i / 255.0) ** gamma) * 255
                        for i in range(256)]).astype('uint8')
        return cv2.LUT(frame, lut)

    def _estimate_gps(self, cx, cy, image_w, image_h):
        """Map a pixel detection to lat/lon/alt/bearing/range.

        Returns (lat, lon, alt, bearing_deg, range_m, laser_locked) or None.
        Range prefers the fresh laser slant range; altitude reflects the
        vertical pixel offset scaled by that range so GPS+alt track distance.
        """
        st = self.vehicle_status
        if st is None or not st.connected:
            return None
        yaw_deg, pitch_deg = self._turret_now()
        nx = (cx / float(image_w) - 0.5) * 2.0
        ny = (cy / float(image_h) - 0.5) * 2.0
        bearing_offset = math.degrees(math.atan(nx * math.tan(self.hfov_rad / 2)))
        heading = st.heading_deg if st.heading_deg else 0.0
        # Camera boresight = nose heading rotated by the turret yaw. Positive
        # turret yaw = CCW = left = DECREASING compass bearing, hence minus.
        boresight = (heading - yaw_deg) % 360.0
        bearing = (boresight + bearing_offset) % 360.0
        laser = self._laser_now()
        # The laser is co-axial with the camera: only trust its range when the
        # box is near the image centre (else the beam is not on the target).
        # Near-sensor-limit returns are rejected in _on_laser as no-hit.
        centered = (abs(nx) < self.laser_center_tol
                    and abs(ny) < self.laser_center_tol)
        laser_locked = laser >= 0.0 and centered
        slant = laser if laser_locked else self.assume_range_m
        # Vertical: turret pitch (positive = down) plus the pixel elevation.
        elev_offset = math.degrees(math.atan(ny * math.tan(self.vfov_rad / 2)))
        elev = pitch_deg + elev_offset
        ground_range = max(1.0, slant * math.cos(math.radians(elev)))
        lat, lon = self._destination(st.latitude_deg, st.longitude_deg,
                                     bearing, ground_range)
        own_alt = float(st.relative_altitude_m)
        alt = own_alt - slant * math.tan(math.radians(elev))
        alt = max(0.0, alt)
        return lat, lon, alt, bearing, float(slant), bool(laser_locked)

    @staticmethod
    def _destination(lat_deg, lon_deg, bearing_deg, range_m):
        m_per_deg_lat = 111320.0
        m_per_deg_lon = 111320.0 * math.cos(math.radians(lat_deg))
        br = math.radians(bearing_deg)
        return (lat_deg + range_m * math.cos(br) / m_per_deg_lat,
                lon_deg + range_m * math.sin(br) / m_per_deg_lon)

    # ---------- real YOLO path ----------
    def _on_image(self, msg):
        self._frame_count += 1
        if self._frame_count % self.frame_stride != 0 or self.model is None:
            return
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:      # noqa: BLE001
            self.get_logger().warn('cv_bridge failed: %s' % e)
            return

        infer_frame = self._night_enhance(frame) if self.night_mode else frame
        results = self.model.predict(infer_frame, verbose=False,
                                     conf=self.conf_threshold,
                                     device=self.infer_device)
        boxes = results[0].boxes
        if boxes is None or len(boxes) == 0:
            return

        names = results[0].names
        best = None
        for box in boxes:
            cls_name = names[int(box.cls[0])]
            conf = float(box.conf[0])
            if self.target_classes and cls_name.lower() not in \
                    [c.lower() for c in self.target_classes]:
                continue
            if best is None or conf > best[1]:
                best = (box, conf, cls_name)

        if best is None:
            return
        box, conf, cls_name = best
        x1, y1, x2, y2 = [float(v) for v in box.xyxy[0]]
        cx = (x1 + x2) / 2.0
        cy = (y1 + y2) / 2.0
        est = self._estimate_gps(cx, cy, frame.shape[1], frame.shape[0])
        if est is None:
            self.get_logger().warn(
                'Detection seen but no vehicle_status yet - skipping')
            return
        lat, lon, alt, bearing, slant, locked = est
        self._publish(lat, lon, alt, conf, cls_name, x1, y1, x2, y2,
                      range_m=slant, bearing_deg=bearing,
                      laser_locked=locked)

    # ---------- simulated path ----------
    def _scan_sim(self):
        rng = np.random.default_rng()
        lat = self.sim_base_lat + float(rng.uniform(-0.004, 0.004))
        lon = self.sim_base_lon + float(rng.uniform(-0.004, 0.004))
        self._publish(lat, lon, 65.0, 0.95, 'sim_intruder')

    # ---------- shared ----------
    def _publish(self, lat, lon, alt, conf, label, x1=0.0, y1=0.0,
                 x2=0.0, y2=0.0, range_m=-1.0, bearing_deg=-1.0,
                 laser_locked=False):
        m = IntruderDetection()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'detector'
        m.latitude = float(lat)
        m.longitude = float(lon)
        m.altitude = float(alt)
        m.confidence = float(conf)
        m.threat_level = 'HIGH' if conf >= 0.85 else (
            'MEDIUM' if conf >= 0.5 else 'LOW')
        # pixel bounding box in the original 1280x720 camera frame so the
        # dashboard can overlay it on the MJPEG feed
        m.roi.x_offset = int(round(x1))
        m.roi.y_offset = int(round(y1))
        m.roi.width = int(round(max(0.0, x2 - x1)))
        m.roi.height = int(round(max(0.0, y2 - y1)))
        m.roi.do_rectify = False
        m.range_m = float(range_m)
        m.bearing_deg = float(bearing_deg)
        m.laser_locked = bool(laser_locked)
        m.night_mode = bool(self.night_mode)
        self.pub.publish(m)
        self.get_logger().info(
            'INTRUDER [%s] at (%.5f, %.5f alt %.1f) conf=%.2f [%s] '
            'range=%.1fm%s bearing=%.0f box=(%d,%d,%d,%d)%s'
            % (label, lat, lon, alt, conf, m.threat_level, range_m,
               ' LASER' if laser_locked else '', bearing_deg,
               m.roi.x_offset, m.roi.y_offset, m.roi.width, m.roi.height,
               ' NIGHT' if self.night_mode else ''))


def main(args=None):
    import rclpy
    from rclpy import init, shutdown, spin

    init()
    node = Detector()
    try:
        spin(node)
    except KeyboardInterrupt:
        pass
    except rclpy.executors.ExternalShutdownException:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            try:
                shutdown()
            except Exception:
                pass


if __name__ == '__main__':
    main()
