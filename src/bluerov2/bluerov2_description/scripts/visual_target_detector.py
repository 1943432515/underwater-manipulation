#!/usr/bin/env python3
"""Estimate a known-size orange target sphere pose from the vehicle camera."""

import math

import cv2
import numpy as np
import rclpy
from sphere_projection import sphere_center_from_pixel_circle
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


class VisualTargetDetector(Node):
    def __init__(self):
        super().__init__("visual_target_detector")
        self.declare_parameter("image_topic", "image")
        self.declare_parameter("camera_info_topic", "camera_info")
        self.declare_parameter("output_topic", "detected_object_pose")
        self.declare_parameter("sphere_diameter", 0.03)
        # Calibrated against the simulated 30 mm sphere at 0.30, 0.50 and
        # 0.60 m camera depth. Set to 1.0 for a different camera/target.
        self.declare_parameter("depth_scale", 0.99)
        self.declare_parameter("projection_model", "legacy")
        self.declare_parameter("sphere_radius_margin_px", 0.5)
        self.declare_parameter("sphere_projection_scale", 1.0)
        self.declare_parameter("diameter_switch_px", 45.0)
        self.declare_parameter("min_area_px", 30.0)
        self.declare_parameter("min_diameter_px", 4.0)
        self.declare_parameter("max_diameter_px", 250.0)
        self.declare_parameter("publish_rate", 10.0)
        self.declare_parameter("hue_low", 0)
        self.declare_parameter("hue_high", 30)
        self.declare_parameter("min_saturation", 90)
        self.declare_parameter("min_value", 70)
        self.bridge = CvBridge()
        self.depth_scale = float(self.get_parameter("depth_scale").value)
        if not math.isfinite(self.depth_scale) or self.depth_scale <= 0.0:
            raise ValueError("depth_scale must be positive and finite")
        self.diameter_switch_px = float(self.get_parameter("diameter_switch_px").value)
        if not math.isfinite(self.diameter_switch_px) or self.diameter_switch_px <= 0.0:
            raise ValueError("diameter_switch_px must be positive and finite")
        self.projection_model = self.get_parameter("projection_model").value
        if self.projection_model not in ("legacy", "sphere_conic"):
            raise ValueError("projection_model must be legacy or sphere_conic")
        self.sphere_radius_margin_px = float(self.get_parameter("sphere_radius_margin_px").value)
        self.sphere_projection_scale = float(self.get_parameter("sphere_projection_scale").value)
        if (not math.isfinite(self.sphere_radius_margin_px) or self.sphere_radius_margin_px < 0
                or not math.isfinite(self.sphere_projection_scale) or self.sphere_projection_scale <= 0):
            raise ValueError("Invalid sphere projection margin or scale")
        self.camera_info = None
        self.latest_detection = None
        self.last_log_time = self.get_clock().now()
        self.publisher = self.create_publisher(
            PoseStamped, self.get_parameter("output_topic").value, 10
        )
        self.info_sub = self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self.on_camera_info,
            qos_profile_sensor_data,
        )
        self.image_sub = self.create_subscription(
            Image,
            self.get_parameter("image_topic").value,
            self.on_image,
            qos_profile_sensor_data,
        )
        rate = float(self.get_parameter("publish_rate").value)
        if rate <= 0.0:
            raise ValueError("publish_rate must be positive")
        self.timer = self.create_timer(1.0 / rate, self.publish_detection)
        self.get_logger().info("Detecting the orange sphere from camera images")

    def on_camera_info(self, msg):
        self.camera_info = msg

    def on_image(self, msg):
        if self.camera_info is None:
            return
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warning(f"Could not decode camera image: {exc}")
            return
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        low = np.array([
            int(self.get_parameter("hue_low").value),
            int(self.get_parameter("min_saturation").value),
            int(self.get_parameter("min_value").value),
        ], dtype=np.uint8)
        high = np.array([
            int(self.get_parameter("hue_high").value), 255, 255
        ], dtype=np.uint8)
        mask = cv2.inRange(hsv, low, high)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        candidates = []
        min_area = float(self.get_parameter("min_area_px").value)
        for contour in contours:
            area = cv2.contourArea(contour)
            if area < min_area:
                continue
            x, y, width, height = cv2.boundingRect(contour)
            aspect = width / max(float(height), 1.0)
            perimeter = cv2.arcLength(contour, True)
            circularity = 4.0 * math.pi * area / max(perimeter * perimeter, 1.0)
            if not 0.55 <= aspect <= 1.8 or circularity < 0.35:
                continue
            moments = cv2.moments(contour)
            if moments["m00"] == 0.0:
                continue
            center = (
                moments["m10"] / moments["m00"],
                moments["m01"] / moments["m00"],
            )
            _, circle_radius_px = cv2.minEnclosingCircle(contour)
            box_diameter_px = 0.5 * (width + height)
            if box_diameter_px >= self.diameter_switch_px and len(contour) >= 5:
                # Ellipse fitting is less sensitive to extreme contour pixels
                # for large, high-resolution blobs.
                try:
                    diameter_px = float(np.mean(cv2.fitEllipse(contour)[1]))
                except cv2.error:
                    diameter_px = box_diameter_px
            else:
                # The enclosing circle recovers subpixel radius better on
                # medium and small blobs where the bounding box is quantized.
                diameter_px = 2.0 * float(circle_radius_px)
            candidates.append((area, center, diameter_px, circle_radius_px))
        if not candidates:
            self.latest_detection = None
            return
        _, (u, v), diameter_px, circle_radius_px = max(candidates, key=lambda item: item[0])
        if not float(self.get_parameter("min_diameter_px").value) <= diameter_px <= float(
            self.get_parameter("max_diameter_px").value
        ):
            self.latest_detection = None
            return
        fx, fy = self.camera_info.k[0], self.camera_info.k[4]
        cx, cy = self.camera_info.k[2], self.camera_info.k[5]
        if fx <= 0.0 or fy <= 0.0:
            return
        if self.projection_model == "sphere_conic":
            try:
                xyz = sphere_center_from_pixel_circle(
                    u, v, circle_radius_px, fx, fy, cx, cy,
                    float(self.get_parameter("sphere_diameter").value) / 2.0,
                    self.sphere_radius_margin_px, self.sphere_projection_scale,
                )
            except ValueError as exc:
                self.latest_detection = None
                self.get_logger().warning(f"Sphere projection rejected: {exc}")
                return
        else:
            depth = (
                fx * float(self.get_parameter("sphere_diameter").value)
                * self.depth_scale / diameter_px
            )
            xyz = ((u - cx) * depth / fx, (v - cy) * depth / fy, depth)
        pose = PoseStamped()
        pose.header = msg.header
        pose.header.frame_id = self.camera_info.header.frame_id or msg.header.frame_id
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = xyz
        pose.pose.orientation.w = 1.0
        self.latest_detection = pose

    def publish_detection(self):
        if self.latest_detection is not None:
            self.publisher.publish(self.latest_detection)
        else:
            now = self.get_clock().now()
            if (now - self.last_log_time).nanoseconds > 5_000_000_000:
                self.get_logger().warning("Target sphere is not visible in the camera image")
                self.last_log_time = now


def main():
    rclpy.init()
    node = VisualTargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
