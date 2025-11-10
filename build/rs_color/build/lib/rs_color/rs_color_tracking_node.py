#!/usr/bin/env python3
import os
import time
import numpy as np
import cv2
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray


class RSColorTracker(Node):
    def __init__(self):
        super().__init__("rs_color_tracker")

        # ---------- Parameters (all have sane defaults) ----------
        self.declare_parameter("update_period_sec", 0.3)
        self.declare_parameter("stream_width", 640)
        self.declare_parameter("stream_height", 480)
        self.declare_parameter("stream_fps", 30)

        # Target color (RGB) and HSV band shaping
        self.declare_parameter("target_rgb", [47, 255, 0])  # green-ish
        self.declare_parameter("hue_margin", 40)            # +/- around H (0..179)
        self.declare_parameter("sat_min", 50)               # S lower bound
        self.declare_parameter("val_min", 50)               # V lower bound
        self.declare_parameter("sat_pad", 200)              # how much we allow below target S
        self.declare_parameter("val_pad", 140)              # how much we allow below target V
        self.declare_parameter("val_max", 225)              # V upper bound (<=255)
        self.declare_parameter("area_min", 500)             # ignore tiny blobs

        # Fetch parameters
        self.update_period_sec = float(self.get_parameter("update_period_sec").value)
        w = int(self.get_parameter("stream_width").value)
        h = int(self.get_parameter("stream_height").value)
        fps = int(self.get_parameter("stream_fps").value)
        target_rgb = np.array(self.get_parameter("target_rgb").value, dtype=np.uint8)
        hue_margin = int(self.get_parameter("hue_margin").value)
        sat_min = int(self.get_parameter("sat_min").value)
        val_min = int(self.get_parameter("val_min").value)
        sat_pad = int(self.get_parameter("sat_pad").value)
        val_pad = int(self.get_parameter("val_pad").value)
        val_max = int(self.get_parameter("val_max").value)
        self.area_min = float(self.get_parameter("area_min").value)

        # ---------- RealSense setup ----------
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(rs.stream.color, w, h, rs.format.bgr8, fps)
        self.pipeline_profile = self.pipeline.start(self.config)
        self.get_logger().info(f"Started RealSense color stream {w}x{h}@{fps} (bgr8)")

        # ---------- Compute HSV bounds from target RGB ----------
        rgb_1x1 = target_rgb.reshape(1, 1, 3)  # shape (1,1,3)
        target_hsv = cv2.cvtColor(rgb_1x1, cv2.COLOR_RGB2HSV)[0, 0]
        H, S, V = map(int, target_hsv)

        lower_h = max(H - hue_margin, 0)
        upper_h = min(H + hue_margin, 179)

        # allow lower S and V, but keep a floor
        lower_s = max(S - sat_pad, sat_min)
        lower_v = max(V - val_pad, val_min)
        upper_s = 255
        upper_v = min(val_max, 255)

        self.lower_color = np.array([lower_h, lower_s, lower_v], dtype=np.uint8)
        self.upper_color = np.array([upper_h, upper_s, upper_v], dtype=np.uint8)

        self.get_logger().info(
            f"Tracking HSV range: lower={self.lower_color.tolist()} "
            f"upper={self.upper_color.tolist()}"
        )

        # ---------- Publisher ----------
        self.pub = self.create_publisher(Int32MultiArray, "color_center", 10)

        # ---------- Timer ----------
        self.timer = self.create_timer(self.update_period_sec, self._on_timer)

    def _on_timer(self):
        # Grab a frame
        frames = self.pipeline.wait_for_frames()
        color_frame = frames.get_color_frame()
        if not color_frame:
            self._publish_center(-1, -1)
            return

        frame = np.asanyarray(color_frame.get_data())     # BGR uint8
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)      # HSV uint8

        # Threshold & clean
        mask = cv2.inRange(hsv, self.lower_color, self.upper_color)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)

        # Find biggest contour
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        cx, cy = -1, -1
        if contours:
            c = max(contours, key=cv2.contourArea)
            if cv2.contourArea(c) > self.area_min:
                x, y, w, h = cv2.boundingRect(c)
                cx, cy = x + w // 2, y + h // 2
                # Optional: debug log occasionally
                self.get_logger().debug(
                    f"bbox=({x},{y},{w},{h}) area={cv2.contourArea(c):.1f} center=({cx},{cy})"
                )

        self._publish_center(cx, cy)

    def _publish_center(self, cx: int, cy: int):
        msg = Int32MultiArray()
        msg.data = [int(cx), int(cy)]
        self.pub.publish(msg)

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except Exception as e:
            self.get_logger().warn(f"Error stopping RealSense pipeline: {e}")
        super().destroy_node()


def main():
    rclpy.init()
    node = RSColorTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
