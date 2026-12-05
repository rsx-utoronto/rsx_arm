#!/usr/bin/env python3
"""
ArUco Tag Position Tester
Detects any ArUco tags in view and overlays their 3D positions on the live stream.
When exactly 4 tags are visible, also solves for the camera pose relative to the
rectangle they sit on (cv2.solvePnP) and draws the rectangle's axes.

Start the camera with depth aligned to color:
    ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
"""

from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.node import Node
import cv2
import pyrealsense2 as rs


class ArucoTester(Node):

    def __init__(self):
        super().__init__('aruco_tester')    

        self.bridge = CvBridge()

        self.camera_sub = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.image_callback,
            10
        )
        # Depth aligned to the color image, so a pixel found in color reads the
        # depth at the same spot; intrinsics therefore come from the color camera
        self.depth_sub = self.create_subscription(
            Image,
            '/camera/camera/aligned_depth_to_color/image_raw',
            self.depth_callback,
            10
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            '/camera/camera/color/camera_info',
            self.camera_info_callback,
            10
        )

        self.last_depth_frame = None
        self.intrinsics_ready = False
        self.rs_intrinsics = None
        self.fx = self.fy = self.ppx = self.ppy = None
        self.dist_coeffs = None  # color camera distortion, if OpenCV-compatible
        self.depth_scale = 0.001  # RealSense: mm -> metres

        # ArUco detector
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters()
        self.detector = cv2.aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        self.get_logger().info('ArUco tester ready.')

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------

    def camera_info_callback(self, msg):
        if self.intrinsics_ready:
            return

        self.fx   = msg.k[0]
        self.fy   = msg.k[4]
        self.ppx  = msg.k[2]
        self.ppy  = msg.k[5]

        self.rs_intrinsics = rs.intrinsics()
        self.rs_intrinsics.width  = msg.width
        self.rs_intrinsics.height = msg.height
        self.rs_intrinsics.fx     = self.fx
        self.rs_intrinsics.fy     = self.fy
        self.rs_intrinsics.ppx    = self.ppx
        self.rs_intrinsics.ppy    = self.ppy
        self.rs_intrinsics.model  = rs.distortion.none
        self.rs_intrinsics.coeffs = [0, 0, 0, 0, 0]

        # Only use the distortion for solvePnP if it's in OpenCV's model
        if msg.distortion_model == 'plumb_bob' and len(msg.d) == 5:
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)

        self.intrinsics_ready = True
        self.get_logger().info(
            f'Intrinsics: fx={self.fx:.1f} fy={self.fy:.1f} '
            f'cx={self.ppx:.1f} cy={self.ppy:.1f} '
            f'distortion={msg.distortion_model}'
        )

    def depth_callback(self, msg):
        try:
            self.last_depth_frame = self.bridge.imgmsg_to_cv2(
                msg, desired_encoding='passthrough'
            )
        except CvBridgeError as e:
            self.get_logger().error(f'Depth conversion error: {e}')

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f'Image conversion error: {e}')
            return

        corners, ids, _ = self.detector.detectMarkers(frame)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)

            for i, marker_id in enumerate(ids.flatten()):
                center = np.mean(corners[i][0], axis=0).astype(int)
                pos3d  = self.deproject(center)
                self.draw_overlay(frame, center, marker_id, pos3d)

        # Camera pose from the 4 tags (solvePnP, no depth)
        if ids is not None and len(ids) == 4 and self.intrinsics_ready:
            centres = [np.mean(c[0], axis=0) for c in corners]
            pose = self.estimate_camera_pose(centres, dist_coeffs=self.dist_coeffs)
            if pose is not None:
                self.draw_pose(frame, pose)
                x, y, z = pose['cam_pos']
                self.get_logger().info(
                    f'Camera in rectangle frame: x={x:+.3f} y={y:+.3f} z={z:.3f} m | '
                    f'distance {pose["distance"]:.3f} m | '
                    f'yaw {pose["yaw_deg"]:+.1f} pitch {pose["pitch_deg"]:+.1f} '
                    f'roll {pose["roll_deg"]:+.1f} deg | '
                    f'view {pose["view_angle_deg"]:.1f} deg | '
                    f'reprojection {pose["reproj_px"]:.2f} px',
                    throttle_duration_sec=1.0)

        # Status bar at the bottom
        n = len(ids) if ids is not None else 0
        status_color = (0, 200, 0) if self.intrinsics_ready else (0, 100, 255)
        status_text  = (
            f'Markers: {n}  |  Depth: {"OK" if self.last_depth_frame is not None else "waiting"}'
            f'  |  Intrinsics: {"OK" if self.intrinsics_ready else "waiting"}'
        )
        cv2.rectangle(frame, (0, frame.shape[0] - 28), (frame.shape[1], frame.shape[0]), (30, 30, 30), -1)
        cv2.putText(frame, status_text, (8, frame.shape[0] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, status_color, 1, cv2.LINE_AA)

        cv2.imshow('ArUco Tester', frame)
        cv2.waitKey(1)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def deproject(self, pixel):
        """
        Return (X, Y, Z) in metres for a pixel centre, or None if unavailable.
        Uses median depth over a small window to reduce noise.
        """
        if not self.intrinsics_ready or self.last_depth_frame is None:
            return None

        x, y = int(pixel[0]), int(pixel[1])
        h, w = self.last_depth_frame.shape

        if not (0 <= x < w and 0 <= y < h):
            return None

        # Median over a 5×5 window to suppress noise / holes
        r = 2
        patch = self.last_depth_frame[
            max(0, y - r):min(h, y + r + 1),
            max(0, x - r):min(w, x + r + 1)
        ]
        valid = patch[patch > 0]
        if valid.size == 0:
            return None

        depth_m = float(np.median(valid)) * self.depth_scale

        # Primary: RealSense SDK
        try:
            return rs.rs2_deproject_pixel_to_point(
                self.rs_intrinsics, [float(x), float(y)], depth_m
            )
        except Exception:
            pass

        # Fallback: pinhole model
        X = (x - self.ppx) * depth_m / self.fx
        Y = (y - self.ppy) * depth_m / self.fy
        return [X, Y, depth_m]

    def estimate_camera_pose(self, marker_pts, rect_width=0.23,
                             rect_height=0.093, dist_coeffs=None):
        """
        Camera pose relative to the keyboard from 4 ArUco marker centres,
        using cv2.solvePnP (no depth needed).

        Args:
            marker_pts:  4 marker centres in pixels [(u, v), ...], any order
            rect_width:  distance between left and right marker centres (m)
            rect_height: distance between top and bottom marker centres (m)
                         Defaults: marker centres 23 cm apart left-right,
                         9.3 cm apart top-bottom.
            dist_coeffs: camera distortion (camera_info.d), or None for zero

        Keyboard frame: origin at the centre of the 4 markers, X to the right,
        Y up (toward the F-row), Z out of the keyboard toward the camera.

        Returns a dict, or None if it fails:
            'cam_pos'    camera position in the keyboard frame [x, y, z] (m)
            'distance'   straight-line camera -> keyboard centre (m)
            'R_cam'      3x3 camera orientation in the keyboard frame
            'rvec','tvec' raw solvePnP result (keyboard frame -> camera frame)
            'reproj_px'  mean reprojection error in pixels (quality check)
            'yaw_deg'    camera pointing left/right; + = toward the rectangle's right (+X)
            'pitch_deg'  camera pointing up/down;    + = toward the rectangle's top (+Y)
            'roll_deg'   camera twist about its own axis; + = clockwise as seen
                         from behind the camera (the rectangle then looks
                         rotated counter-clockwise in the image)
            'view_angle_deg' angle between the rectangle's normal and the line
                         from its centre to the camera; 0 = straight-on
            All angles are 0 when the camera faces the rectangle square-on.
        """
        if not self.intrinsics_ready or len(marker_pts) != 4:
            return None

        pts = np.asarray(marker_pts, dtype=np.float64).reshape(4, 2)

        # Order as TL, TR, BR, BL. Sorting by angle around the centroid puts
        # them in clockwise order; the keyboard is wider than tall, so the
        # longer pair of edges is top/bottom, and the higher one (smaller
        # image y) is the top. Works for camera roll up to ~90 deg.
        c = pts.mean(axis=0)
        p = pts[np.argsort(np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0]))]
        edge = np.linalg.norm(p - np.roll(p, -1, axis=0), axis=1)  # edge i -> i+1
        long_edges = [0, 2] if edge[0] + edge[2] >= edge[1] + edge[3] else [1, 3]
        top = min(long_edges, key=lambda i: p[i, 1] + p[(i + 1) % 4, 1])
        image_pts = np.roll(p, -top, axis=0)

        w, h = rect_width / 2.0, rect_height / 2.0
        object_pts = np.array([[-w,  h, 0.0],   # TL
                               [ w,  h, 0.0],   # TR
                               [ w, -h, 0.0],   # BR
                               [-w, -h, 0.0]])  # BL

        K = np.array([[self.fx, 0.0, self.ppx],
                      [0.0, self.fy, self.ppy],
                      [0.0, 0.0, 1.0]])
        dist = (np.zeros(5) if dist_coeffs is None
                else np.asarray(dist_coeffs, dtype=np.float64))

        # SQPnP finds the globally best pose (IPPE picked a wrong solution
        # when looking straight at the rectangle), then refine it
        ok, rvec, tvec = cv2.solvePnP(object_pts, image_pts, K, dist,
                                      flags=cv2.SOLVEPNP_SQPNP)
        if not ok:
            return None
        rvec, tvec = cv2.solvePnPRefineLM(object_pts, image_pts, K, dist,
                                          rvec, tvec)

        R, _ = cv2.Rodrigues(rvec)          # keyboard frame -> camera frame
        cam_pos = (-R.T @ tvec).flatten()   # camera origin in keyboard frame

        projected, _ = cv2.projectPoints(object_pts, rvec, tvec, K, dist)
        reproj = float(np.mean(np.linalg.norm(
            projected.reshape(4, 2) - image_pts, axis=1)))

        # Camera angles in the rectangle frame. R.T's columns are the camera's
        # x (image right), y (image down), z (optical axis) in that frame.
        R_cam = R.T
        look = R_cam[:, 2]                       # where the camera points
        yaw = np.degrees(np.arctan2(look[0], -look[2]))
        pitch = np.degrees(np.arctan2(look[1], np.hypot(look[0], look[2])))
        # Roll: twist of the camera's x axis away from "level", where level
        # means the image x axis has no component along the rectangle's Y (up)
        level_x = np.cross([0.0, -1.0, 0.0], look)
        level_x /= max(np.linalg.norm(level_x), 1e-9)
        level_y = np.cross(look, level_x)
        roll = np.degrees(np.arctan2(R_cam[:, 0] @ level_y, R_cam[:, 0] @ level_x))
        view = np.degrees(np.arccos(np.clip(
            cam_pos[2] / max(np.linalg.norm(cam_pos), 1e-9), -1.0, 1.0)))

        return {
            'cam_pos': cam_pos,
            'distance': float(np.linalg.norm(tvec)),
            'R_cam': R_cam,
            'yaw_deg': float(yaw),
            'pitch_deg': float(pitch),
            'roll_deg': float(roll),
            'view_angle_deg': float(view),
            'rvec': rvec,
            'tvec': tvec,
            'reproj_px': reproj,
            'K': K,
            'dist': dist,
        }

    def draw_pose(self, frame, pose):
        """Draw the rectangle's axes at its centre and the camera pose text."""
        # X red (right), Y green (up), Z blue (out toward the camera), 5 cm long
        cv2.drawFrameAxes(frame, pose['K'], pose['dist'],
                          pose['rvec'], pose['tvec'], 0.05)

        x, y, z = pose['cam_pos']
        good = pose['reproj_px'] < 2.0
        lines = [
            'Camera pose (rectangle frame)',
            f'X:{x:+.3f}m  Y:{y:+.3f}m  Z:{z:+.3f}m',
            f'Dist: {pose["distance"]:.3f}m',
            f'Yaw:{pose["yaw_deg"]:+.1f}  Pitch:{pose["pitch_deg"]:+.1f}  '
            f'Roll:{pose["roll_deg"]:+.1f} deg',
            f'View angle: {pose["view_angle_deg"]:.1f} deg off square',
            f'Reproj: {pose["reproj_px"]:.2f}px {"OK" if good else "CHECK SIZE"}',
        ]
        line_h, pad, box_w = 20, 6, 330
        box_h = len(lines) * line_h + 2 * pad
        cv2.rectangle(frame, (8, 8), (8 + box_w, 8 + box_h), (20, 20, 20), -1)
        cv2.rectangle(frame, (8, 8), (8 + box_w, 8 + box_h),
                      (0, 220, 0) if good else (0, 140, 255), 1)
        for j, line in enumerate(lines):
            cv2.putText(frame, line, (8 + pad, 8 + pad + (j + 1) * line_h - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0) if j == 0 else (200, 255, 200), 1, cv2.LINE_AA)

    def draw_overlay(self, frame, center, marker_id, pos3d):
        """Draw marker ID and 3D position above the marker centre."""
        cx, cy = center

        if pos3d is not None:
            x3, y3, z3 = pos3d
            lines = [
                f'ID: {marker_id}',
                f'X:{x3:+.3f}m',
                f'Y:{y3:+.3f}m',
                f'Z:{z3:.3f}m',
            ]
        else:
            lines = [f'ID: {marker_id}', 'depth: N/A']

        # Pill background then text
        line_h   = 18
        padding  = 4
        box_w    = 90
        box_h    = len(lines) * line_h + padding * 2
        box_x    = cx - box_w // 2
        box_y    = cy - box_h - 14  # sit just above the marker

        cv2.rectangle(frame,
                      (box_x, box_y),
                      (box_x + box_w, box_y + box_h),
                      (20, 20, 20), -1)
        cv2.rectangle(frame,
                      (box_x, box_y),
                      (box_x + box_w, box_y + box_h),
                      (0, 220, 0), 1)

        for j, line in enumerate(lines):
            color = (0, 255, 0) if j == 0 else (200, 255, 200)
            cv2.putText(frame, line,
                        (box_x + padding, box_y + padding + (j + 1) * line_h - 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)

        # Dot at marker centre
        cv2.circle(frame, (cx, cy), 4, (0, 255, 0), -1)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoTester()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()