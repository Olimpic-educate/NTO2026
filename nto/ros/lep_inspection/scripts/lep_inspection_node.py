#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""LEP inspection mission node for Clover 4 / ROS 1 Noetic.

The node deliberately does NOT read world_description.json, Gazebo model states,
model names, or any random-world generator output. It uses only:
  * the forward camera image + CameraInfo;
  * TF from the forward camera to aruco_map;
  * Clover simple_offboard services for flight/navigation;
  * the known physical dimensions/relative geometry specified by the task's
    submitted SDF generator (these are model dimensions, not random ground truth).

Published topic:
  /insulators  std_msgs/String containing a JSON object.

Services:
  /start_mission  std_srvs/Trigger
  /stop_mission   std_srvs/Trigger  (return to start and land)
  /kill_switch   std_srvs/Trigger  (SITL disarm; not a normal landing)

IMPORTANT:
This package is a configurable ROS implementation, not a substitute for
checking the actual camera installation. The provided archive contains no
front-camera URDF/Gazebo plugin, CameraInfo topic, or front-camera TF frame.
Those must exist before this node can perform visual inspection. Check the
README.md before the first run. Start with SITL only, never on a real aircraft.
"""

import json
import math
import queue
import threading
import time
from collections import OrderedDict, deque

import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from tf.transformations import quaternion_matrix

from clover import srv as clover_srv

try:
    from mavros_msgs.srv import CommandBool
except ImportError:
    CommandBool = None


COLOR_TO_STATE = {
    "black": "Исправен",
    "brown": "Износ",
    "red": "Дефект",
}

WORLD_UP = np.array([0.0, 0.0, 1.0], dtype=np.float64)


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def angle_error(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def is_finite(value):
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def normalize_xy(vector):
    vector = np.asarray(vector, dtype=np.float64).reshape(2)
    norm = float(np.linalg.norm(vector))
    if norm < 1e-8:
        raise ValueError("Cannot normalize a zero-length horizontal vector")
    return vector / norm


def order_quad_points(points):
    """Order four approximately upright image points as TL, TR, BR, BL."""
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    center = np.mean(pts, axis=0)
    angles = np.arctan2(pts[:, 1] - center[1], pts[:, 0] - center[0])
    pts = pts[np.argsort(angles)]

    # Start at the upper-left image point.
    start = int(np.argmin(pts[:, 0] + pts[:, 1]))
    pts = np.roll(pts, -start, axis=0)

    # Ensure the second point is upper-right, not lower-left.
    if pts[1, 0] < pts[3, 0]:
        pts = pts[[0, 3, 2, 1]]
    return pts.astype(np.float32)


class LEPInspectionNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.mission_lock = threading.Lock()

        self.stop_event = threading.Event()
        self.kill_event = threading.Event()
        self.image_queue = queue.Queue(maxsize=1)

        self.mission_thread = None
        self.vision_thread = None
        self.mission_started_once = False
        self.takeoff_sent = False
        self.landing_sent = False
        self.home = None
        self.status = "IDLE"

        self.last_image_arrival = 0.0
        self.last_image_processed = 0.0
        self.last_publish_wall = 0.0
        self.processed_frames = 0

        # ROS topics and frames. The archive itself does not define these camera
        # topics, so they are intentionally configurable rather than guessed
        # from a particular URDF.
        self.front_image_topic = rospy.get_param(
            "~front_image_topic", "/front_camera/image_raw")
        self.front_info_topic = rospy.get_param(
            "~front_info_topic", "/front_camera/camera_info")
        self.front_frame_override = rospy.get_param("~front_camera_frame", "")
        self.map_frame = rospy.get_param("~map_frame", "aruco_map")
        self.result_topic = rospy.get_param("~result_topic", "/insulators")

        # Mission geometry and flight settings (metres, radians, seconds).
        self.simulation_mode = bool(rospy.get_param("~simulation_mode", True))
        self.auto_start = bool(rospy.get_param("~auto_start", False))
        self.takeoff_height = float(rospy.get_param("~takeoff_height", 2.2))
        self.search_height = float(rospy.get_param("~search_height", 2.2))
        self.inspect_height = float(rospy.get_param("~inspect_height", 1.75))
        self.takeoff_speed = float(rospy.get_param("~takeoff_speed", 0.45))
        self.search_speed = float(rospy.get_param("~search_speed", 0.55))
        self.inspect_speed = float(rospy.get_param("~inspect_speed", 0.35))
        self.position_tolerance = float(rospy.get_param("~position_tolerance", 0.25))
        self.position_timeout = float(rospy.get_param("~position_timeout", 35.0))
        self.heading_tolerance = float(rospy.get_param("~heading_tolerance", 0.16))
        self.heading_timeout = float(rospy.get_param("~heading_timeout", 7.0))
        self.search_dwell = float(rospy.get_param("~search_dwell", 0.75))
        self.inspect_dwell = float(rospy.get_param("~inspect_dwell", 6.0))
        self.inspection_standoff = float(rospy.get_param("~inspection_standoff", 1.55))
        self.inspection_retry_count = int(rospy.get_param("~inspection_retry_count", 2))

        self.search_min = float(rospy.get_param("~search_min", -4.5))
        self.search_max = float(rospy.get_param("~search_max", 4.5))
        self.search_step = float(rospy.get_param("~search_step", 2.25))
        self.search_headings = [float(v) for v in rospy.get_param(
            "~search_headings", [0.0, 1.57079632679, 3.14159265359, -1.57079632679])]
        self.expected_support_count = int(rospy.get_param("~expected_support_count", 3))

        # Dimensions read from the submitted generate_lep_world.py / SDF.
        # The detected pose is the FRONT SURFACE of the blue plate. Its parent
        # model is offset 0.20261 m from the support axis and the blue box front
        # surface adds another 0.006 m.
        self.plate_size = float(rospy.get_param("~plate_size", 0.198))
        self.plate_center_height = float(rospy.get_param("~plate_center_height", 0.906764))
        self.plate_front_offset = float(rospy.get_param("~plate_front_offset", 0.20861))
        self.upper_insulator_height = float(rospy.get_param("~upper_insulator_height", 1.2))
        self.lower_insulator_height = float(rospy.get_param("~lower_insulator_height", 0.9))
        self.upper_half_span = float(rospy.get_param("~upper_half_span", 0.646))
        self.lower_half_span = float(rospy.get_param("~lower_half_span", 0.703))
        self.insulator_depth = float(rospy.get_param("~insulator_depth", -0.20861))
        # STL bounds along its local X axis are approximately -0.011..+0.183 m.
        # The model is placed by its hook/origin, so the colour body midpoint is
        # about 0.086 m below the supplied attachment height after the SDF pitch.
        self.insulator_colour_sample_drop = float(rospy.get_param(
            "~insulator_colour_sample_drop", 0.086))
        # The SDF currently rotates the blue plate by yaw + 181.07 deg, i.e.
        # 1.07 deg away from an exact 180-degree reversal of the line axis.
        self.plate_axis_skew = math.radians(float(rospy.get_param(
            "~plate_axis_skew_degrees", 1.07)))

        # Vision tuning.
        self.process_hz = float(rospy.get_param("~process_hz", 4.0))
        self.blue_h_min = int(rospy.get_param("~blue_h_min", 88))
        self.blue_h_max = int(rospy.get_param("~blue_h_max", 140))
        self.blue_s_min = int(rospy.get_param("~blue_s_min", 65))
        self.blue_v_min = int(rospy.get_param("~blue_v_min", 45))
        self.minimum_plate_area = float(rospy.get_param("~minimum_plate_area", 70.0))
        self.minimum_plate_side_px = float(rospy.get_param("~minimum_plate_side_px", 10.0))
        self.maximum_reprojection_error = float(rospy.get_param("~maximum_reprojection_error", 4.0))
        self.maximum_plate_range = float(rospy.get_param("~maximum_plate_range", 3.5))
        self.colour_roi_radius_m = float(rospy.get_param("~colour_roi_radius_m", 0.036))
        self.minimum_colour_pixels = int(rospy.get_param("~minimum_colour_pixels", 12))
        self.minimum_colour_fraction = float(rospy.get_param("~minimum_colour_fraction", 0.20))
        self.vote_window = int(rospy.get_param("~vote_window", 9))
        self.minimum_vote_count = int(rospy.get_param("~minimum_vote_count", 3))
        self.minimum_vote_fraction = float(rospy.get_param("~minimum_vote_fraction", 0.60))
        self.support_merge_distance = float(rospy.get_param("~support_merge_distance", 0.65))
        self.max_position_samples = int(rospy.get_param("~max_position_samples", 31))

        self.kill_service_name = rospy.get_param(
            "~kill_disarm_service", "/mavros/cmd/arming")

        self.camera_matrix = None
        self.dist_coeffs = None
        self.camera_info_received = False
        self.camera_info_size = None

        # support_id -> robust observations and current detections.
        self.supports = OrderedDict()
        self.next_support_number = 1

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.result_pub = rospy.Publisher(
            self.result_topic, String, queue_size=1, latch=True)
        self.status_pub = rospy.Publisher(
            "~status", String, queue_size=1, latch=True)

        self.image_sub = rospy.Subscriber(
            self.front_image_topic, Image, self.image_callback,
            queue_size=1, buff_size=2 ** 24)
        self.info_sub = rospy.Subscriber(
            self.front_info_topic, CameraInfo, self.camera_info_callback,
            queue_size=1)

        self.get_telemetry = rospy.ServiceProxy(
            "/get_telemetry", clover_srv.GetTelemetry)
        self.navigate = rospy.ServiceProxy("/navigate", clover_srv.Navigate)
        self.land = rospy.ServiceProxy("/land", Trigger)

        self.start_srv = rospy.Service(
            "/start_mission", Trigger, self.start_mission_service)
        self.stop_srv = rospy.Service(
            "/stop_mission", Trigger, self.stop_mission_service)
        self.kill_srv = rospy.Service(
            "/kill_switch", Trigger, self.kill_switch_service)

        self.vision_thread = threading.Thread(
            target=self.vision_worker, name="lep_vision", daemon=True)
        self.vision_thread.start()

        self.publish_status("IDLE")
        self.publish_results(force=True)
        rospy.loginfo("LEP inspection node ready")
        rospy.loginfo("Front image: %s", self.front_image_topic)
        rospy.loginfo("Front CameraInfo: %s", self.front_info_topic)
        rospy.loginfo("Map frame: %s; results: %s", self.map_frame, self.result_topic)
        rospy.loginfo("Services: /start_mission, /stop_mission, /kill_switch")
        rospy.logwarn("This node uses vision only; world_description.json is not read")

        if self.auto_start:
            rospy.Timer(rospy.Duration(2.0), self._auto_start_once, oneshot=True)

    # ---------------------------------------------------------------- ROS callbacks

    def _auto_start_once(self, _event):
        self.start_mission_service(None)

    def camera_info_callback(self, msg):
        k = np.asarray(msg.K, dtype=np.float64).reshape(3, 3)
        d = np.asarray(msg.D, dtype=np.float64)
        if d.size == 0:
            d = np.zeros(5, dtype=np.float64)
        if k[0, 0] <= 0.0 or k[1, 1] <= 0.0:
            rospy.logwarn_throttle(5.0, "Invalid CameraInfo focal length")
            return
        with self.lock:
            self.camera_matrix = k
            self.dist_coeffs = d
            self.camera_info_size = (int(msg.width), int(msg.height))
            self.camera_info_received = True

    def image_callback(self, msg):
        self.last_image_arrival = time.monotonic()
        # Keep only the newest frame. This prevents a slow vision callback from
        # processing seconds-old images after the drone has already moved.
        try:
            self.image_queue.put_nowait(msg)
        except queue.Full:
            try:
                self.image_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.image_queue.put_nowait(msg)
            except queue.Full:
                pass

    def vision_worker(self):
        while not rospy.is_shutdown():
            try:
                msg = self.image_queue.get(timeout=0.5)
            except queue.Empty:
                continue

            interval = 1.0 / max(0.5, self.process_hz)
            now = time.monotonic()
            remaining = interval - (now - self.last_image_processed)
            if remaining > 0.0:
                time.sleep(remaining)
            self.last_image_processed = time.monotonic()

            try:
                self.process_image(msg)
            except Exception as exc:
                rospy.logerr_throttle(3.0, "Vision worker error: %s", str(exc))

    # ------------------------------------------------------------ Camera geometry

    def detect_blue_quads(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(
            hsv,
            np.array([self.blue_h_min, self.blue_s_min, self.blue_v_min], dtype=np.uint8),
            np.array([self.blue_h_max, 255, 255], dtype=np.uint8),
        )
        kernel = np.ones((3, 3), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=2)

        found = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = found[-2]
        quads = []
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area < self.minimum_plate_area:
                continue
            perimeter = float(cv2.arcLength(contour, True))
            if perimeter < 1.0:
                continue
            approx = cv2.approxPolyDP(contour, 0.025 * perimeter, True)
            if len(approx) == 4 and cv2.isContourConvex(approx):
                points = approx.reshape(4, 2)
            else:
                points = cv2.boxPoints(cv2.minAreaRect(contour))

            ordered = order_quad_points(points)
            side_lengths = [
                float(np.linalg.norm(ordered[(i + 1) % 4] - ordered[i]))
                for i in range(4)
            ]
            short_side = min(side_lengths)
            long_side = max(side_lengths)
            if short_side < self.minimum_plate_side_px:
                continue
            if long_side / max(1.0, short_side) > 1.55:
                continue
            quads.append((area, ordered))

        quads.sort(key=lambda item: item[0], reverse=True)
        # A maximum of three supports exists in this task. The fifth item is a
        # little headroom for false blue objects while keeping CPU use bounded.
        return [item[1] for item in quads[:5]]

    def solve_plate_pnp(self, image_points, camera_matrix, dist_coeffs):
        half = self.plate_size / 2.0
        object_points = np.array([
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float32)
        image_points = np.asarray(image_points, dtype=np.float32).reshape(4, 2)

        candidates = []
        try:
            result = cv2.solvePnPGeneric(
                object_points, image_points, camera_matrix, dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if result and bool(result[0]):
                for rvec, tvec in zip(result[1], result[2]):
                    if float(tvec.reshape(3)[2]) <= 0.0:
                        continue
                    projected, _ = cv2.projectPoints(
                        object_points, rvec, tvec, camera_matrix, dist_coeffs)
                    error = float(np.sqrt(np.mean(np.sum(
                        (projected.reshape(4, 2) - image_points) ** 2, axis=1))))
                    candidates.append((error, rvec, tvec))
        except (AttributeError, cv2.error, TypeError):
            candidates = []

        if not candidates:
            ok, rvec, tvec = cv2.solvePnP(
                object_points, image_points, camera_matrix, dist_coeffs,
                flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok or float(tvec.reshape(3)[2]) <= 0.0:
                return None
            projected, _ = cv2.projectPoints(
                object_points, rvec, tvec, camera_matrix, dist_coeffs)
            error = float(np.sqrt(np.mean(np.sum(
                (projected.reshape(4, 2) - image_points) ** 2, axis=1))))
            candidates.append((error, rvec, tvec))

        candidates.sort(key=lambda item: item[0])
        error, rvec, tvec = candidates[0]
        if error > self.maximum_reprojection_error:
            return None
        if float(np.linalg.norm(tvec)) > self.maximum_plate_range:
            return None
        return rvec.reshape(3, 1), tvec.reshape(3, 1), error

    def canonical_plate_rotation(self, rvec_camera, camera_position_map,
                                 plate_position_map, rotation_map_camera):
        """Build plate axes from its visible normal and map vertical.

        The blue plate is a plain square, not an ArUco marker. Its in-plane
        rotation is visually ambiguous. We therefore use the measured plane
        normal, the known map vertical, and the task's front-view convention:
        +Y is up and +X is image-right when looking at the blue face.
        """
        rotation_camera_plate, _ = cv2.Rodrigues(rvec_camera)
        rotation_map_plate_raw = np.dot(rotation_map_camera, rotation_camera_plate)
        normal = rotation_map_plate_raw[:, 2].copy()

        # The visible blue face must point towards the camera.
        toward_camera = camera_position_map - plate_position_map
        if float(np.dot(normal, toward_camera)) < 0.0:
            normal = -normal

        # The plate plane is vertical. Remove small pitch/roll errors from the
        # PnP normal before constructing an orthonormal, map-aligned basis.
        normal[2] = 0.0
        normal_xy = normalize_xy(normal[:2])
        z_axis = np.array([normal_xy[0], normal_xy[1], 0.0], dtype=np.float64)
        y_axis = WORLD_UP.copy()
        # Camera-right for a camera looking inward is up x outward-normal.
        x_axis = np.cross(y_axis, z_axis)
        x_axis /= max(1e-9, float(np.linalg.norm(x_axis)))
        rotation_map_plate = np.column_stack((x_axis, y_axis, z_axis))

        # Numerical cleanup should preserve a proper right-handed rotation.
        if np.linalg.det(rotation_map_plate) < 0.0:
            rotation_map_plate[:, 0] *= -1.0
        return rotation_map_plate

    def classify_insulators(self, image, camera_matrix, dist_coeffs,
                            rvec_camera_plate, tvec_camera_plate):
        """Project a colour sample near each insulator body's geometric midpoint."""
        # Numbering is the view from the BLUE front face:
        # 1 upper-right, 2 upper-left, 3 lower-left, 4 lower-right.
        # The generator's plate angle is yaw + 181.07 deg, so its horizontal
        # axis differs from the line axis by 1.07 deg. Account for that tiny
        # skew in both local X and local Z coordinates.
        c_skew = math.cos(self.plate_axis_skew)
        s_skew = math.sin(self.plate_axis_skew)
        upper_x = self.upper_half_span * c_skew
        lower_x = self.lower_half_span * c_skew
        upper_z = self.upper_half_span * s_skew
        lower_z = self.lower_half_span * s_skew
        upper_y = (self.upper_insulator_height - self.insulator_colour_sample_drop
                   - self.plate_center_height)
        lower_y = (self.lower_insulator_height - self.insulator_colour_sample_drop
                   - self.plate_center_height)
        local_points = {
            1: [upper_x, upper_y, self.insulator_depth + upper_z],
            2: [-upper_x, upper_y, self.insulator_depth - upper_z],
            3: [-lower_x, lower_y, self.insulator_depth - lower_z],
            4: [lower_x, lower_y, self.insulator_depth + lower_z],
        }
        numbers = (1, 2, 3, 4)
        object_points = np.asarray([local_points[n] for n in numbers], dtype=np.float32)
        projected, _ = cv2.projectPoints(
            object_points, rvec_camera_plate, tvec_camera_plate,
            camera_matrix, dist_coeffs)
        projected = projected.reshape(-1, 2)
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        image_h, image_w = hsv.shape[:2]

        rotation_camera_plate, _ = cv2.Rodrigues(rvec_camera_plate)
        found = {}
        for number, pixel, local_point in zip(numbers, projected, object_points):
            point_camera = (np.dot(rotation_camera_plate, local_point.reshape(3))
                            + tvec_camera_plate.reshape(3))
            depth = float(point_camera[2])
            if depth <= 0.05:
                continue

            px, py = int(round(float(pixel[0]))), int(round(float(pixel[1])))
            if px < 0 or py < 0 or px >= image_w or py >= image_h:
                continue

            fx = float(camera_matrix[0, 0])
            radius = int(clamp(
                fx * self.colour_roi_radius_m / depth, 3.0, 28.0))
            x0, x1 = max(0, px - radius), min(image_w, px + radius + 1)
            y0, y1 = max(0, py - radius), min(image_h, py + radius + 1)
            patch = hsv[y0:y1, x0:x1]
            if patch.size == 0:
                continue

            yy, xx = np.ogrid[:patch.shape[0], :patch.shape[1]]
            cx, cy = px - x0, py - y0
            disk = (xx - cx) ** 2 + (yy - cy) ** 2 <= max(2, radius - 1) ** 2
            h = patch[:, :, 0]
            s = patch[:, :, 1]
            v = patch[:, :, 2]

            red = (((h <= 9) | (h >= 171)) & (s >= 95) & (v >= 45) & disk)
            brown = ((h >= 5) & (h <= 28) & (s >= 65) &
                     (v >= 30) & (v <= 210) & (~red) & disk)
            black = ((v <= 72) & (s <= 170) & disk)

            fractions = {
                "red": float(np.count_nonzero(red)),
                "brown": float(np.count_nonzero(brown)),
                "black": float(np.count_nonzero(black)),
            }
            valid_pixels = max(1.0, float(np.count_nonzero(disk)))
            colour = max(fractions, key=fractions.get)
            fraction = fractions[colour] / valid_pixels
            if int(fractions[colour]) < self.minimum_colour_pixels:
                continue
            if fraction < self.minimum_colour_fraction:
                continue

            found[number] = {
                "color": colour,
                "state": COLOR_TO_STATE[colour],
                "confidence": float(clamp(fraction, 0.0, 1.0)),
                "pixel": [px, py],
            }
        return found

    def process_image(self, msg):
        with self.lock:
            if self.camera_matrix is None:
                return
            camera_matrix = self.camera_matrix.copy()
            dist_coeffs = self.dist_coeffs.copy()

        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, "cv_bridge conversion failed: %s", str(exc))
            return

        with self.lock:
            info_size = self.camera_info_size
        if info_size is not None and (int(msg.width), int(msg.height)) != info_size:
            rospy.logwarn_throttle(
                5.0, "Image size %dx%d differs from CameraInfo %dx%d",
                int(msg.width), int(msg.height), info_size[0], info_size[1])
            return

        frame_id = self.front_frame_override or msg.header.frame_id
        if not frame_id:
            rospy.logwarn_throttle(
                5.0, "Image has no frame_id; set ~front_camera_frame or publish a frame_id")
            return

        quads = self.detect_blue_quads(image)
        if not quads:
            return

        stamp = msg.header.stamp if msg.header.stamp != rospy.Time() else rospy.Time(0)
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, frame_id, stamp, rospy.Duration(0.15))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn_throttle(
                5.0, "No TF %s -> %s: %s", frame_id, self.map_frame, str(exc))
            return

        tr = transform.transform.translation
        qr = transform.transform.rotation
        translation_map_camera = np.array([tr.x, tr.y, tr.z], dtype=np.float64)
        rotation_map_camera = quaternion_matrix([qr.x, qr.y, qr.z, qr.w])[:3, :3]
        camera_position_map = translation_map_camera

        changed = False
        for quad in quads:
            solved = self.solve_plate_pnp(quad, camera_matrix, dist_coeffs)
            if solved is None:
                continue
            raw_rvec, tvec, reprojection_error = solved
            plate_position_map = (
                np.dot(rotation_map_camera, tvec.reshape(3)) + translation_map_camera)

            rotation_map_plate = self.canonical_plate_rotation(
                raw_rvec, camera_position_map, plate_position_map, rotation_map_camera)

            # The blue square is detected at its outer/front surface. The
            # support-axis point is below the plate and behind that surface.
            base_offset_plate = np.array([
                0.0, -self.plate_center_height, -self.plate_front_offset],
                dtype=np.float64)
            base_position_map = plate_position_map + np.dot(
                rotation_map_plate, base_offset_plate)
            front = rotation_map_plate[:, 2]

            support_id = self.upsert_support(
                base_position_map[0], base_position_map[1],
                front[0], front[1],
                float(np.linalg.norm(tvec)), reprojection_error)

            # Convert the canonical plate axes back into camera coordinates so
            # the number-to-pixel projection follows the front-view convention.
            rotation_camera_plate = np.dot(rotation_map_camera.T, rotation_map_plate)
            rvec_camera_plate, _ = cv2.Rodrigues(rotation_camera_plate)
            if float(np.linalg.norm(tvec)) <= self.maximum_plate_range:
                detections = self.classify_insulators(
                    image, camera_matrix, dist_coeffs,
                    rvec_camera_plate, tvec)
                if detections:
                    self.add_colour_votes(support_id, detections)
            changed = True

        self.processed_frames += 1
        if changed:
            self.publish_results()

    # -------------------------------------------------------------- Result store

    def upsert_support(self, x, y, front_x, front_y, distance, reprojection_error):
        observation = (float(x), float(y), float(front_x), float(front_y),
                       float(distance), float(reprojection_error))
        with self.lock:
            nearest_id = None
            nearest_distance = float("inf")
            for support_id, support in self.supports.items():
                current = math.hypot(float(x) - support["x"], float(y) - support["y"])
                if current < nearest_distance:
                    nearest_distance = current
                    nearest_id = support_id

            if nearest_id is None or nearest_distance > self.support_merge_distance:
                support_id = "support_%03d" % self.next_support_number
                self.next_support_number += 1
                self.supports[support_id] = {
                    "samples": deque(maxlen=self.max_position_samples),
                    "votes": {1: deque(maxlen=self.vote_window),
                              2: deque(maxlen=self.vote_window),
                              3: deque(maxlen=self.vote_window),
                              4: deque(maxlen=self.vote_window)},
                    "insulators": {},
                    "x": float(x),
                    "y": float(y),
                    "front_x": float(front_x),
                    "front_y": float(front_y),
                    "best_range": float(distance),
                }
                support = self.supports[support_id]
            else:
                support_id = nearest_id
                support = self.supports[support_id]

            # Repeated detections are merged. Close-range observations and low
            # reprojection error carry more weight than distant detections.
            fx, fy = normalize_xy([front_x, front_y])
            if fx * support["front_x"] + fy * support["front_y"] < 0.0:
                fx, fy = -fx, -fy
            quality = 1.0 / (max(0.5, distance) ** 2 * (1.0 + reprojection_error))
            support["samples"].append((float(x), float(y), fx, fy, quality))
            samples = list(support["samples"])
            weights = np.asarray([v[4] for v in samples], dtype=np.float64)
            weights = weights / max(1e-12, float(np.sum(weights)))
            support["x"] = float(sum(w * sample[0] for w, sample in zip(weights, samples)))
            support["y"] = float(sum(w * sample[1] for w, sample in zip(weights, samples)))
            mean_front = np.array([
                sum(w * sample[2] for w, sample in zip(weights, samples)),
                sum(w * sample[3] for w, sample in zip(weights, samples)),
            ])
            mean_front /= max(1e-9, float(np.linalg.norm(mean_front)))
            support["front_x"] = float(mean_front[0])
            support["front_y"] = float(mean_front[1])
            support["best_range"] = min(float(support["best_range"]), float(distance))
            return support_id

    def add_colour_votes(self, support_id, detections):
        changed = False
        with self.lock:
            support = self.supports.get(support_id)
            if support is None:
                return False
            for number, detection in detections.items():
                number = int(number)
                votes = support["votes"][number]
                votes.append((detection["color"], float(detection["confidence"])))
                if len(votes) < self.minimum_vote_count:
                    continue

                counts = {}
                confidence_sums = {}
                for colour, confidence in votes:
                    counts[colour] = counts.get(colour, 0) + 1
                    confidence_sums[colour] = confidence_sums.get(colour, 0.0) + confidence
                winner = max(counts, key=counts.get)
                fraction = float(counts[winner]) / float(len(votes))
                mean_confidence = confidence_sums[winner] / float(counts[winner])
                if fraction < self.minimum_vote_fraction:
                    continue
                if mean_confidence < self.minimum_colour_fraction:
                    continue

                previous = support["insulators"].get(number)
                record = {
                    "number": number,
                    "color": winner,
                    "state": COLOR_TO_STATE[winner],
                    "confidence": round(float(mean_confidence), 3),
                    "vote_fraction": round(float(fraction), 3),
                }
                if previous != record:
                    support["insulators"][number] = record
                    changed = True
        if changed:
            self.publish_results()
        return changed

    def snapshot_results(self):
        with self.lock:
            supports = []
            insulators = []
            for support_id, support in self.supports.items():
                found_numbers = sorted(int(n) for n in support["insulators"].keys())
                supports.append({
                    "id": support_id,
                    "x": round(float(support["x"]), 4),
                    "y": round(float(support["y"]), 4),
                    "front_direction": [
                        round(float(support["front_x"]), 4),
                        round(float(support["front_y"]), 4)],
                    "insulators_found": found_numbers,
                })
                for number in found_numbers:
                    item = support["insulators"][number]
                    insulators.append({
                        "support_id": support_id,
                        "support_x": round(float(support["x"]), 4),
                        "support_y": round(float(support["y"]), 4),
                        "number": int(number),
                        "color": item["color"],
                        "state": item["state"],
                        "confidence": float(item["confidence"]),
                        "vote_fraction": float(item["vote_fraction"]),
                    })

            return {
                "schema_version": 1,
                "frame_id": self.map_frame,
                "stamp": rospy.Time.now().to_sec(),
                "mission_status": self.status,
                "supports_detected": len(supports),
                "insulators_detected": len(insulators),
                "supports": supports,
                "insulators": insulators,
            }

    def publish_results(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_publish_wall < 0.20:
            return
        self.last_publish_wall = now
        payload = self.snapshot_results()
        self.result_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        rospy.loginfo_throttle(
            3.0, "Published %s: %d supports, %d insulators",
            self.result_topic, payload["supports_detected"], payload["insulators_detected"])

    # ------------------------------------------------------------- Mission services

    def start_mission_service(self, _request):
        with self.mission_lock:
            if self.mission_started_once:
                return TriggerResponse(
                    success=False,
                    message="Миссия уже запускалась; повторный взлёт в этом запуске запрещён")
            if self.mission_thread is not None and self.mission_thread.is_alive():
                return TriggerResponse(success=False, message="Миссия уже выполняется")
            self.mission_started_once = True
            self.stop_event.clear()
            self.kill_event.clear()
            self.takeoff_sent = False
            self.landing_sent = False
            self.home = None
            self.publish_status("STARTING")
            self.mission_thread = threading.Thread(
                target=self.run_mission, name="lep_mission", daemon=True)
            self.mission_thread.start()
        return TriggerResponse(success=True, message="Миссия запущена")

    def stop_mission_service(self, _request):
        if self.mission_thread is None or not self.mission_thread.is_alive():
            return TriggerResponse(success=False, message="Активной миссии нет")
        self.stop_event.set()
        self.publish_status("STOP_REQUESTED")
        return TriggerResponse(
            success=True, message="Остановка принята: возврат к точке старта и одна посадка")

    def kill_switch_service(self, _request):
        if self.mission_thread is None or not self.mission_thread.is_alive():
            return TriggerResponse(success=False, message="Активной миссии нет")
        if not self.simulation_mode:
            self.stop_event.set()
            return TriggerResponse(
                success=False,
                message="Kill switch disarm разрешён только в SITL; запрошен обычный возврат и посадка")
        if CommandBool is None:
            self.stop_event.set()
            return TriggerResponse(
                success=False,
                message="mavros_msgs/CommandBool недоступен; будет выполнен возврат и посадка")

        self.stop_event.set()
        self.publish_status("KILL_SWITCH_DISARMING")
        try:
            rospy.wait_for_service(self.kill_service_name, timeout=2.0)
            disarm = rospy.ServiceProxy(self.kill_service_name, CommandBool)
            response = disarm(value=False)
            if bool(getattr(response, "success", False)):
                self.kill_event.set()
                self.publish_status("KILLED_DISARMED")
                return TriggerResponse(success=True, message="PX4 SITL подтвердил disarm")
            return TriggerResponse(
                success=False,
                message="PX4 не подтвердил disarm; нода выполнит возврат и посадку")
        except Exception as exc:
            rospy.logerr("Kill switch disarm failed: %s", str(exc))
            return TriggerResponse(
                success=False,
                message="Disarm не выполнен; будет предпринята обычная посадка: %s" % exc)

    def publish_status(self, status):
        with self.lock:
            self.status = str(status)
        self.status_pub.publish(String(data=str(status)))
        self.publish_results(force=True)
        rospy.loginfo("Mission status: %s", status)

    # --------------------------------------------------------------- Clover flight

    def wait_for_services(self):
        for name in ("/get_telemetry", "/navigate", "/land"):
            rospy.loginfo("Waiting for Clover service %s", name)
            rospy.wait_for_service(name, timeout=30.0)

    def get_map_telemetry(self):
        return self.get_telemetry(frame_id=self.map_frame)

    def wait_for_map_telemetry(self, timeout=30.0):
        deadline = time.monotonic() + timeout
        last_error = None
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.stop_event.is_set() or self.kill_event.is_set():
                raise RuntimeError("Mission interrupted before takeoff")
            try:
                telemetry = self.get_map_telemetry()
                if all(is_finite(v) for v in (telemetry.x, telemetry.y, telemetry.z)):
                    return telemetry
            except Exception as exc:
                last_error = exc
            time.sleep(0.25)
        raise RuntimeError(
            "Нет телеметрии в frame '%s'. Проверьте нижнюю камеру и ArUco map: %s" %
            (self.map_frame, last_error))

    def wait_for_front_camera(self, timeout=25.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.stop_event.is_set() or self.kill_event.is_set():
                raise RuntimeError("Mission interrupted before takeoff")
            with self.lock:
                calibration_ready = self.camera_info_received
            image_ready = (time.monotonic() - self.last_image_arrival) < 2.0
            if calibration_ready and image_ready:
                return
            time.sleep(0.2)
        raise RuntimeError(
            "Нет фронтальной камеры/CameraInfo. Ожидаю %s и %s" %
            (self.front_image_topic, self.front_info_topic))

    def call_navigate(self, x, y, z, yaw=float("nan"), speed=None,
                      frame_id=None, auto_arm=False):
        response = self.navigate(
            x=float(x), y=float(y), z=float(z), yaw=float(yaw),
            speed=float(speed if speed is not None else self.search_speed),
            frame_id=frame_id or self.map_frame,
            auto_arm=bool(auto_arm))
        if hasattr(response, "success") and not response.success:
            raise RuntimeError("/navigate failed: %s" % getattr(response, "message", "unknown"))
        return response

    def wait_at(self, x, y, z, timeout=None, ignore_stop=False):
        deadline = time.monotonic() + (timeout or self.position_timeout)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.kill_event.is_set() or (self.stop_event.is_set() and not ignore_stop):
                return False
            telemetry = self.get_map_telemetry()
            values = (telemetry.x, telemetry.y, telemetry.z)
            if not all(is_finite(v) for v in values):
                time.sleep(0.2)
                continue

            distance_xy = math.hypot(float(telemetry.x) - x, float(telemetry.y) - y)
            distance_z = abs(float(telemetry.z) - z)
            velocity_ok = True
            velocity = (getattr(telemetry, "vx", float("nan")),
                        getattr(telemetry, "vy", float("nan")),
                        getattr(telemetry, "vz", float("nan")))
            if all(is_finite(v) for v in velocity):
                speed = math.sqrt(sum(float(v) ** 2 for v in velocity))
                velocity_ok = speed < 0.45
            if (distance_xy <= self.position_tolerance and
                    distance_z <= 0.22 and velocity_ok):
                return True
            time.sleep(0.20)
        raise RuntimeError("Timeout reaching (%.2f, %.2f, %.2f)" % (x, y, z))

    def wait_for_heading(self, target_yaw, timeout=None):
        deadline = time.monotonic() + (timeout or self.heading_timeout)
        last_yaw = float("nan")
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.stop_event.is_set() or self.kill_event.is_set():
                return False
            try:
                telemetry = self.get_map_telemetry()
                last_yaw = float(telemetry.yaw)
                if is_finite(last_yaw) and abs(angle_error(last_yaw, target_yaw)) <= self.heading_tolerance:
                    return True
            except Exception:
                pass
            time.sleep(0.15)
        rospy.logwarn("Heading settle timeout: target=%.2f current=%.2f", target_yaw, last_yaw)
        return False

    def interruptible_wait(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if self.stop_event.is_set() or self.kill_event.is_set():
                return False
            time.sleep(min(0.1, deadline - time.monotonic()))
        return True

    # --------------------------------------------------------------- Search/flight

    def make_search_points(self):
        if self.search_step <= 0.0 or self.search_max <= self.search_min:
            raise RuntimeError("Invalid search grid: max must be greater than min and step > 0")
        values = []
        value = self.search_min
        while value <= self.search_max + 1e-6:
            values.append(round(value, 4))
            value += self.search_step
        if not values or values[-1] < self.search_max - 0.1:
            values.append(self.search_max)

        points = []
        for row, y in enumerate(values):
            xs = values if row % 2 == 0 else list(reversed(values))
            for x in xs:
                points.append((x, y))
        return points

    def get_support_count(self):
        with self.lock:
            return len(self.supports)

    def search_supports(self):
        points = self.make_search_points()
        total = len(points)
        for index, (x, y) in enumerate(points):
            if self.stop_event.is_set() or self.kill_event.is_set() or rospy.is_shutdown():
                return

            self.publish_status("SEARCH %d/%d" % (index + 1, total))
            self.call_navigate(
                x, y, self.search_height, yaw=float("nan"),
                speed=self.search_speed, frame_id=self.map_frame)
            if not self.wait_at(x, y, self.search_height):
                return

            for heading in self.search_headings:
                if self.stop_event.is_set() or self.kill_event.is_set():
                    return
                self.call_navigate(
                    x, y, self.search_height, yaw=heading,
                    speed=0.30, frame_id=self.map_frame)
                self.wait_for_heading(heading)
                if not self.interruptible_wait(self.search_dwell):
                    return

                count = self.get_support_count()
                rospy.loginfo("Survey: %d unique supports detected", count)
                if count >= self.expected_support_count:
                    rospy.loginfo("All expected supports detected; ending survey")
                    return

    def ordered_support_targets(self):
        with self.lock:
            targets = []
            for support_id, support in self.supports.items():
                targets.append((support_id, support["x"], support["y"],
                                support["front_x"], support["front_y"]))

        if len(targets) < 2:
            return targets
        points = np.asarray([[item[1], item[2]] for item in targets], dtype=np.float64)
        centered = points - np.mean(points, axis=0)
        covariance = np.dot(centered.T, centered)
        values, vectors = np.linalg.eigh(covariance)
        axis = vectors[:, int(np.argmax(values))]
        projection = np.dot(centered, axis)
        order = np.argsort(projection)
        return [targets[int(i)] for i in order]

    def support_insulator_count(self, support_id):
        with self.lock:
            support = self.supports.get(support_id)
            return len(support["insulators"]) if support else 0

    def inspect_supports(self):
        targets = self.ordered_support_targets()
        if not targets:
            rospy.logwarn("No supports were found; skipping close inspection")
            return

        for index, target in enumerate(targets):
            if self.stop_event.is_set() or self.kill_event.is_set() or rospy.is_shutdown():
                return
            support_id, sx, sy, front_x, front_y = target
            front_x, front_y = normalize_xy([front_x, front_y])
            rospy.loginfo("Inspecting %s at (%.2f, %.2f)", support_id, sx, sy)

            for attempt in range(self.inspection_retry_count):
                if self.stop_event.is_set() or self.kill_event.is_set():
                    return
                standoff = max(1.05, self.inspection_standoff - 0.25 * attempt)
                target_x = sx + front_x * standoff
                target_y = sy + front_y * standoff
                yaw_to_support = math.atan2(sy - target_y, sx - target_x)

                self.publish_status(
                    "INSPECT %s %d/%d pass %d/%d" %
                    (support_id, index + 1, len(targets), attempt + 1, self.inspection_retry_count))
                self.call_navigate(
                    target_x, target_y, self.inspect_height,
                    yaw=yaw_to_support, speed=self.inspect_speed,
                    frame_id=self.map_frame)
                if not self.wait_at(target_x, target_y, self.inspect_height):
                    return
                self.wait_for_heading(yaw_to_support)
                if not self.interruptible_wait(self.inspect_dwell):
                    return
                self.publish_results()

                found = self.support_insulator_count(support_id)
                rospy.loginfo("%s: classified %d/4 insulators", support_id, found)
                if found >= 4:
                    break

    def return_home_and_land(self):
        if self.landing_sent or self.kill_event.is_set():
            return
        if self.home is not None:
            home_x, home_y = self.home
            self.publish_status("RETURNING_HOME")
            try:
                self.call_navigate(
                    home_x, home_y, self.search_height,
                    yaw=float("nan"), speed=self.search_speed,
                    frame_id=self.map_frame)
                self.wait_at(
                    home_x, home_y, self.search_height,
                    timeout=max(40.0, self.position_timeout), ignore_stop=True)
            except Exception as exc:
                rospy.logerr(
                    "Return navigation failed; landing at current position: %s", str(exc))

        if self.kill_event.is_set() or self.landing_sent:
            return
        self.landing_sent = True
        self.publish_status("LANDING")
        response = self.land()
        if hasattr(response, "success") and not response.success:
            raise RuntimeError("/land failed: %s" % getattr(response, "message", "unknown"))

        # Confirmation only; do not send a second landing command.
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            try:
                telemetry = self.get_telemetry(frame_id=self.map_frame)
                if hasattr(telemetry, "armed") and not telemetry.armed:
                    break
            except Exception:
                pass
            time.sleep(0.4)

    def run_mission(self):
        mission_error = None
        try:
            self.publish_status("PREFLIGHT")
            self.wait_for_services()
            self.wait_for_front_camera()

            # Obtain a valid aruco_map position BEFORE arming. This is both the
            # survey reference and the return-to-start point.
            telemetry = self.wait_for_map_telemetry(timeout=35.0)
            self.home = (float(telemetry.x), float(telemetry.y))
            rospy.loginfo("Home in %s: x=%.3f y=%.3f", self.map_frame,
                          self.home[0], self.home[1])

            if self.stop_event.is_set() or self.kill_event.is_set():
                return

            self.publish_status("TAKEOFF")
            self.takeoff_sent = True
            self.call_navigate(
                self.home[0], self.home[1], self.takeoff_height,
                yaw=float("nan"), speed=self.takeoff_speed,
                frame_id=self.map_frame, auto_arm=True)
            if not self.wait_at(self.home[0], self.home[1], self.takeoff_height):
                raise RuntimeError("Takeoff interrupted")

            self.publish_status("SEARCHING_SUPPORTS")
            self.search_supports()

            if self.kill_event.is_set():
                return
            if not self.stop_event.is_set():
                count = self.get_support_count()
                if count < self.expected_support_count:
                    rospy.logwarn(
                        "Found %d/%d supports; continuing with partial detections",
                        count, self.expected_support_count)
                self.inspect_supports()

        except Exception as exc:
            mission_error = exc
            rospy.logerr("Mission error: %s", str(exc))

        finally:
            if self.kill_event.is_set():
                self.publish_status("KILLED_DISARMED")
            elif self.takeoff_sent:
                try:
                    self.return_home_and_land()
                except Exception as exc:
                    rospy.logerr("Return/landing error: %s", str(exc))
                    self.publish_status("RETURN_OR_LANDING_FAILED")

            if mission_error is not None:
                self.publish_status("FAILED: %s" % str(mission_error))
            elif self.kill_event.is_set():
                self.publish_status("KILLED_DISARMED")
            else:
                snapshot = self.snapshot_results()
                complete = (
                    snapshot["supports_detected"] >= self.expected_support_count and
                    snapshot["insulators_detected"] >= self.expected_support_count * 4)
                self.publish_status("FINISHED" if complete else "FINISHED_PARTIAL")
            self.publish_results(force=True)


def main():
    rospy.init_node("lep_inspection_node")
    node = LEPInspectionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
