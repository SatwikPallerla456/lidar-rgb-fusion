#!/usr/bin/env python3
# coding: utf-8
#
# Colorize cones from RGB image + 3D cone positions.
# Inputs:
#   - sensor_msgs/Image  (/front_camera_rgb/image_raw)
#   - sensor_msgs/CameraInfo (/front_camera_rgb/camera_info_fixed)
#   - geometry_msgs/PoseArray (/cones/poses) in Cam_F (non-optical)
# Output:
#   - bristol_msgs/ConeArrayWithCovariance → /camera_cones_coloured
#
# Cam_F → optical mapping:
#   z_opt = x_cam,  x_opt = -y_cam,  y_opt = -z_cam
#
# QoS: RELIABLE everywhere.

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from rclpy.duration import Duration

from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseArray, Point
from std_msgs.msg import Header
from bristol_msgs.msg import ConeArrayWithCovariance, ConeWithCovariance

import numpy as np
import cv2
from cv_bridge import CvBridge


def qos_reliable(depth: int = 10) -> QoSProfile:
    return QoSProfile(depth=depth, reliability=QoSReliabilityPolicy.RELIABLE)


class ColorizeCones(Node):
    def __init__(self):
        super().__init__('colorize_cones')


        self.declare_parameter('image_topic', '/front_camera_rgb/image_raw')
        self.declare_parameter('camera_info_topic', '/front_camera_rgb/camera_info_fixed')
        self.declare_parameter('cones_topic', '/cones/poses')
        self.declare_parameter('output_topic', '/camera_cones_coloured')


        self.declare_parameter('fx', 1108.7333333333331)
        self.declare_parameter('fy', 1108.7333333333331)
        self.declare_parameter('cx', 640.0)
        self.declare_parameter('cy', 360.0)
        self.declare_parameter('image_width', 1280)
        self.declare_parameter('image_height', 720)

        # ROI sampling + gating (baked-in)
        self.declare_parameter('roi_half', 24)     
        self.declare_parameter('min_pixels', 30)   
        self.declare_parameter('min_z_opt', 0.2)
        self.declare_parameter('in_bounds_margin_px', 4.0)
        self.declare_parameter('max_image_age_sec', 0.50)

        # HSV thresholds (OpenCV hue 0..179)
        self.declare_parameter('h_blue_min', 70)
        self.declare_parameter('h_blue_max', 140)
        self.declare_parameter('h_yel_min', 10)
        self.declare_parameter('h_yel_max', 50)
        self.declare_parameter('h_org_min', 1)
        self.declare_parameter('h_org_max', 8)
        self.declare_parameter('s_min', 50)
        self.declare_parameter('v_min', 50)
        self.declare_parameter('big_orange_min_roi_px', 440)

        # >>> Added: vertical bias for ROI placement (pixels)
        self.declare_parameter('y_bias_px', -12)
        # <<<

        # --- Load params ---
        gp = lambda k: self.get_parameter(k).value
        self.image_topic = gp('image_topic')
        self.camera_info_topic = gp('camera_info_topic')
        self.cones_topic = gp('cones_topic')
        self.output_topic = gp('output_topic')

        self.fx = float(gp('fx')); self.fy = float(gp('fy'))
        self.cx = float(gp('cx')); self.cy = float(gp('cy'))
        self.img_w = int(gp('image_width')); self.img_h = int(gp('image_height'))

        self.roi_half = int(gp('roi_half'))
        self.min_pixels = int(gp('min_pixels'))
        self.min_z_opt = float(gp('min_z_opt'))
        self.margin = float(gp('in_bounds_margin_px'))
        self.max_age = float(gp('max_image_age_sec'))

        self.h_blue_min = int(gp('h_blue_min')); self.h_blue_max = int(gp('h_blue_max'))
        self.h_yel_min = int(gp('h_yel_min'));  self.h_yel_max  = int(gp('h_yel_max'))
        self.h_org_min = int(gp('h_org_min'));  self.h_org_max  = int(gp('h_org_max'))
        self.s_min = int(gp('s_min')); self.v_min = int(gp('v_min'))
        self.big_orange_min_roi_px = int(gp('big_orange_min_roi_px'))

        # >>> Added: load y-bias
        self.y_bias_px = int(gp('y_bias_px'))
        # <<<

        # --- Comms (RELIABLE) ---
        self.bridge = CvBridge()
        self.last_img = None          # (rclpy.Time, np.ndarray)
        self.last_caminfo = None      # CameraInfo

        self.create_subscription(Image, self.image_topic, self.cb_image, qos_reliable(10))
        self.create_subscription(CameraInfo, self.camera_info_topic, self.cb_caminfo, qos_reliable(10))
        self.create_subscription(PoseArray, self.cones_topic, self.cb_cones, qos_reliable(50))
        self.pub = self.create_publisher(ConeArrayWithCovariance, self.output_topic, qos_reliable(10))

        self.get_logger().info(
            f"[colorize_cones] img={self.image_topic} ci={self.camera_info_topic} cones={self.cones_topic} "
            f"→ {self.output_topic} | roi_half={self.roi_half} min_pixels={self.min_pixels}"
        )

    # --- Callbacks ---
    def cb_image(self, msg: Image):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        except Exception as e:
            self.get_logger().warn(f"cv_bridge failed: {e}")
            return
        self.last_img = (self.get_clock().now(), cv_img)

    def cb_caminfo(self, msg: CameraInfo):
        self.last_caminfo = msg

    def cb_cones(self, pa: PoseArray):
        if self.last_img is None:
            return
        stamp, cv_img = self.last_img
        if (self.get_clock().now() - stamp) > Duration(seconds=self.max_age):
            return

        fx, fy, cx, cy = self._intrinsics()
        h, w = cv_img.shape[:2]

        blue, yellow, orange, big_orange, unknown = [], [], [], [], []

        for pose in pa.poses:
            # Cam_F (non-optical) → optical
            x_cam, y_cam, z_cam = pose.position.x, pose.position.y, pose.position.z
            z_opt, x_opt, y_opt = x_cam, -y_cam, -z_cam
            if z_opt <= self.min_z_opt:
                unknown.append(self._cw(pose.position)); continue

            u = fx * (x_opt / z_opt) + cx
            v = fy * (y_opt / z_opt) + cy

            # >>> Added: apply vertical pixel bias
            v = v + self.y_bias_px
            # <<<

            if not self._in_bounds(u, v, w, h, self.margin):
                unknown.append(self._cw(pose.position)); continue

            # ROI (use pixel count, not raw array size)
            x0 = int(max(0, u - self.roi_half)); x1 = int(min(w, u + self.roi_half + 1))
            y0 = int(max(0, v - self.roi_half)); y1 = int(min(h, v + self.roi_half + 1))
            roi = cv_img[y0:y1, x0:x1]
            roi_px = (y1 - y0) * (x1 - x0)
            if roi_px < self.min_pixels:
                unknown.append(self._cw(pose.position)); continue

            hsv = cv2.cvtColor(roi, cv2.COLOR_RGB2HSV)
            H, S, V = hsv[..., 0], hsv[..., 1], hsv[..., 2]

            m_blue = ((H >= self.h_blue_min) & (H <= self.h_blue_max) & (S >= self.s_min) & (V >= self.v_min))
            m_yel  = ((H >= self.h_yel_min)  & (H <= self.h_yel_max)  & (S >= self.s_min) & (V >= self.v_min))
            m_org  = ((H >= self.h_org_min)  & (H <= self.h_org_max)  & (S >= self.s_min) & (V >= self.v_min))

            c_blue = int(m_blue.sum()); c_yel = int(m_yel.sum()); c_org = int(m_org.sum())

            if max(c_blue, c_yel, c_org) == 0:
                unknown.append(self._cw(pose.position))
            else:
                if c_blue >= c_yel and c_blue >= c_org:
                    blue.append(self._cw(pose.position))
                elif c_yel >= c_blue and c_yel >= c_org:
                    yellow.append(self._cw(pose.position))
                else:
                    if roi_px >= self.big_orange_min_roi_px:
                        big_orange.append(self._cw(pose.position))
                    else:
                        orange.append(self._cw(pose.position))

        out = ConeArrayWithCovariance()
        out.header = Header()
        out.header.stamp = pa.header.stamp
        out.header.frame_id = pa.header.frame_id or 'Cam_F'
        out.blue_cones = blue
        out.yellow_cones = yellow
        out.orange_cones = orange
        out.big_orange_cones = big_orange
        out.unknown_color_cones = unknown

        self.pub.publish(out)

    # --- Helpers ---
    def _intrinsics(self):
        fx, fy, cx, cy = self.fx, self.fy, self.cx, self.cy
        if self.last_caminfo:
            # Use all values from CameraInfo K matrix when available
            fx = float(self.last_caminfo.k[0])
            fy = float(self.last_caminfo.k[4])
            cx = float(self.last_caminfo.k[2])
            cy = float(self.last_caminfo.k[5])
        return fx, fy, cx, cy

    @staticmethod
    def _cw(p: Point) -> ConeWithCovariance:
        c = ConeWithCovariance()
        c.point.x = float(p.x); c.point.y = float(p.y); c.point.z = float(p.z)
        return c

    @staticmethod
    def _in_bounds(u, v, w, h, margin):
        return (margin <= u < (w - margin)) and (margin <= v < (h - margin))


def main():
    rclpy.init()
    node = ColorizeCones()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()