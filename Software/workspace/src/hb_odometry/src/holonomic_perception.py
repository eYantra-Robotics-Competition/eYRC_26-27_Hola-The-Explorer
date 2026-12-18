#!/usr/bin/env python3
# Copyright (c) 2026 e-Yantra, IIT Bombay. All rights reserved.
# This source code is the intellectual property of e-Yantra, IIT Bombay,
# provided solely for eYRC 2026-27 (Theme: Hola The Explorer).
# Sharing or redistribution of this material, in whole or in part, is not permitted.
"""Perception node for Hola The Explorer (eYRC 2026-27), Task 5 onwards.

Reads the overhead camera, finds the robots' ArUco markers and publishes where
each robot is on the arena, on /bot_pose (hb_interfaces/msg/Poses2D).

How it works, for every camera frame:
  1. Undistort the frame with your camera calibration (ost.yaml from Task 4A).
  2. Find the ArUco markers (DICT_4X4_50).
  3. The four corner markers (IDs 1 to 4) lie on the floor at known places, so
     their centres give a homography: a map from image pixels to arena
     centimetres. Like arena_check.py, it uses the marker centres, so it does
     not matter which way a corner marker is turned.
  4. For each robot marker (IDs 11, 12, 13), map its centre and the middle of
     its top edge to the arena. The top edge points to the robot's front, so
     the direction between the two points is the robot's heading.
  5. The robot's marker is above the floor, so the camera sees it a little
     further from the point under the camera than it really is. Both points are
     pulled back towards that point by (camera height - marker height) /
     camera height.

Arena frame (the same as Task 4A and Task 2A): origin at the top-left corner,
x to the right, y down, in centimetres. Heading w in radians: 0 faces +x, -pi/2
faces up, and it grows clockwise.

Run (stop any other program that uses the camera first):
    ros2 run hb_odometry holonomic_perception.py --ros-args \\
        -p calib:=$HOME/task_4a/ost.yaml -p camera_index:=0 -p bot_height_cm:=10.0

Parameters:
    calib             path to your ost.yaml (required)
    camera_index      0 for /dev/video0, 2 for /dev/video2, ...   (default 0)
    bot_height_cm     height of the robot markers above the floor  (default 10.0)
    camera_height_cm  height of the camera lens above the floor    (default 244.0)
    show_window       show the "Detected Markers" window           (default true)
"""
import math
import os

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node

from hb_interfaces.msg import Pose2D, Poses2D

WIDTH, HEIGHT = 1920, 1080            # the resolution every task uses
ARENA_CM = 243.84                     # 8 ft
CORNER_CENTRES_CM = {                 # corner marker centres, as in arena_check.py
    1: (10.0, 10.0),                  # top-left
    2: (ARENA_CM - 10.0, 10.0),       # top-right
    3: (ARENA_CM - 10.0, ARENA_CM - 10.0),  # bottom-right
    4: (10.0, ARENA_CM - 10.0),       # bottom-left
}
ROBOT_IDS = {11: "r1", 12: "r2", 13: "r3"}
ROBOT_COLOURS = {11: (0, 0, 255), 12: (0, 165, 255), 13: (255, 255, 0)}   # BGR


def load_calibration(path):
    """ost.yaml from camera_calibration -> (camera matrix, distortion, (w, h))."""
    with open(path) as f:
        data = yaml.safe_load(f)
    K = np.array(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    D = np.array(data["distortion_coefficients"]["data"], dtype=np.float64).ravel()
    size = (int(data["image_width"]), int(data["image_height"]))
    return K, D, size


def make_detector():
    """An ArUco detector that works with OpenCV 4.5 (Ubuntu 22.04) and 4.7+."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    new_api = hasattr(cv2.aruco, "ArucoDetector")                 # OpenCV >= 4.7
    params = cv2.aruco.DetectorParameters() if new_api else cv2.aruco.DetectorParameters_create()
    params.minMarkerPerimeterRate = 0.015
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if new_api:
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        return lambda gray: detector.detectMarkers(gray)
    return lambda gray: cv2.aruco.detectMarkers(gray, dictionary, parameters=params)


def pt(xy):
    """A point for OpenCV's drawing functions: a tuple of plain ints."""
    return int(round(float(xy[0]))), int(round(float(xy[1])))


def wrap(angle):
    """Angle in radians -> the same angle between -pi and pi."""
    return math.atan2(math.sin(angle), math.cos(angle))


class Perception(Node):
    def __init__(self):
        super().__init__("holonomic_perception")

        calib = os.path.expanduser(self.declare_parameter("calib", "").value)
        camera_index = int(self.declare_parameter("camera_index", 0).value)
        self.bot_height = float(self.declare_parameter("bot_height_cm", 10.0).value)
        self.camera_height = float(self.declare_parameter("camera_height_cm", 244.0).value)
        self.show_window = bool(self.declare_parameter("show_window", True).value)

        if not calib or not os.path.isfile(calib):
            raise RuntimeError(
                f"calibration file '{calib}' not found. Pass your ost.yaml from Task 4A: "
                "-p calib:=$HOME/task_4a/ost.yaml")
        if not 0.0 <= self.bot_height < self.camera_height:
            raise RuntimeError("bot_height_cm must be at least 0 and less than camera_height_cm")

        K, D, size = load_calibration(calib)
        if size != (WIDTH, HEIGHT):
            raise RuntimeError(f"{calib} is for {size[0]}x{size[1]}; calibrate at {WIDTH}x{HEIGHT}")
        # Same undistortion as arena_check.py (alpha = 0), done once as a pixel map.
        new_K, _ = cv2.getOptimalNewCameraMatrix(K, D, size, 0)
        self.map1, self.map2 = cv2.initUndistortRectifyMap(K, D, None, new_K, size, cv2.CV_16SC2)
        self.principal_point = (new_K[0, 2], new_K[1, 2])

        self.cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"could not open /dev/video{camera_index}. Is another program using it?")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        got = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        if got != (WIDTH, HEIGHT):
            raise RuntimeError(f"the camera gave {got[0]}x{got[1]}, not {WIDTH}x{HEIGHT}")

        self.detect = make_detector()
        self.corner_px = {}          # corner marker ID -> its last seen centre, pixels
        self.H = None                # homography: undistorted pixels -> arena cm (floor)
        self.nadir = None            # the floor point straight below the camera, cm

        self.pub = self.create_publisher(Poses2D, "/bot_pose", 10)
        if self.show_window:
            cv2.namedWindow("Detected Markers", cv2.WINDOW_NORMAL)
            cv2.resizeWindow("Detected Markers", 960, 540)
        # cap.read() waits for the next frame, so this runs at the camera's rate.
        self.timer = self.create_timer(0.001, self.step)
        self.get_logger().info(
            f"started: camera /dev/video{camera_index}, marker height {self.bot_height} cm, "
            f"camera height {self.camera_height} cm. Waiting for corner markers 1 to 4...")

    # ---------------------------------------------------------------- geometry
    def to_arena(self, px):
        """Undistorted pixel -> floor point in arena cm."""
        pt = cv2.perspectiveTransform(np.array([[px]], dtype=np.float64), self.H)
        return pt[0, 0]

    def correct_height(self, floor_pt):
        """A point at marker height, seen as floor_pt -> its true position."""
        scale = (self.camera_height - self.bot_height) / self.camera_height
        return self.nadir + (floor_pt - self.nadir) * scale

    def update_homography(self, found):
        changed = False
        for marker_id in CORNER_CENTRES_CM:
            if marker_id in found:
                centre = found[marker_id].mean(axis=0)
                old = self.corner_px.get(marker_id)
                if old is None or np.linalg.norm(old - centre) > 0.5:
                    self.corner_px[marker_id] = centre
                    changed = True
        if not changed or len(self.corner_px) < 4:
            return
        src = np.array([self.corner_px[i] for i in CORNER_CENTRES_CM], dtype=np.float32)
        dst = np.array([CORNER_CENTRES_CM[i] for i in CORNER_CENTRES_CM], dtype=np.float32)
        first = self.H is None
        self.H = cv2.getPerspectiveTransform(src, dst).astype(np.float64)
        # The camera looks straight down, so the image centre (principal point)
        # is the floor point below it.
        self.nadir = self.to_arena(self.principal_point)
        if first:
            self.get_logger().info(
                "all four corner markers found: publishing /bot_pose "
                f"(camera above x={self.nadir[0]:.1f}, y={self.nadir[1]:.1f} cm)")

    def robot_pose(self, marker_id, corners):
        """Marker corners (top-left, top-right, bottom-right, bottom-left) -> Pose2D."""
        centre = self.correct_height(self.to_arena(corners.mean(axis=0)))
        front = self.correct_height(self.to_arena((corners[0] + corners[1]) / 2))
        pose = Pose2D()
        pose.id = int(marker_id)
        pose.x = float(centre[0])
        pose.y = float(centre[1])
        pose.w = float(wrap(math.atan2(front[1] - centre[1], front[0] - centre[0])))
        return pose

    # ---------------------------------------------------------------- loop
    def step(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn("could not read a camera frame", throttle_duration_sec=2.0)
            return
        image = cv2.remap(frame, self.map1, self.map2, cv2.INTER_LINEAR)
        corners, ids, _ = self.detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))

        found, seen_twice = {}, set()
        if ids is not None:
            for c, marker_id in zip(corners, ids.ravel()):
                marker_id = int(marker_id)
                if marker_id in found:
                    seen_twice.add(marker_id)
                found[marker_id] = c.reshape(4, 2).astype(np.float64)
        for marker_id in seen_twice:
            self.get_logger().warn(f"marker {marker_id} is seen more than once: ignoring it",
                                   throttle_duration_sec=2.0)
            found.pop(marker_id)

        self.update_homography(found)
        if self.H is None:
            missing = [i for i in CORNER_CENTRES_CM if i not in self.corner_px]
            self.get_logger().warn(f"corner markers not found yet: {missing}", throttle_duration_sec=2.0)
        else:
            msg = Poses2D()
            for marker_id in ROBOT_IDS:
                if marker_id in found:
                    msg.poses.append(self.robot_pose(marker_id, found[marker_id]))
            self.pub.publish(msg)
            if msg.poses:
                self.get_logger().info(
                    "  ".join(f"{ROBOT_IDS[p.id]}: x={p.x:.1f} y={p.y:.1f} w={p.w:+.3f}" for p in msg.poses),
                    throttle_duration_sec=1.0)

        if self.show_window:
            self.draw(image, found)
            cv2.imshow("Detected Markers", image)
            cv2.waitKey(1)

    def draw(self, image, found):
        for marker_id, c in found.items():
            pts = c.astype(np.int32)
            if marker_id in CORNER_CENTRES_CM:
                cv2.polylines(image, [pts], True, (255, 0, 0), 3)
                cv2.putText(image, str(marker_id), pt(pts[0]), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 0, 0), 2)
            elif marker_id in ROBOT_IDS:
                colour = ROBOT_COLOURS[marker_id]
                cv2.polylines(image, [pts], True, colour, 3)
                centre = c.mean(axis=0)
                front = (c[0] + c[1]) / 2
                tip = centre + 2.5 * (front - centre)        # an arrow towards the robot's front
                cv2.arrowedLine(image, pt(centre), pt(tip), colour, 3, tipLength=0.3)
                cv2.putText(image, ROBOT_IDS[marker_id], pt(centre + (20, -20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.0, colour, 2)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Perception()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        print(f"[holonomic_perception] ERROR: {e}")
    finally:
        if node is not None:
            node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
