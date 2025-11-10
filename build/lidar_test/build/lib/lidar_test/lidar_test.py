#!/usr/bin/env python3
import math
import os
import csv
from typing import List, Dict, Any

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

class ScanRecorder(Node):
    def __init__(self):
        super().__init__('scan_recorder')

        # Parameters
        self.declare_parameter('topic', '/scan')
        self.declare_parameter('output_csv', 'scan_dump.csv')
        self.declare_parameter('buffer_size', 0)  # 0 = unlimited; else ring buffer length
        self.declare_parameter('auto_dump_on_shutdown', True)

        self.topic = self.get_parameter('topic').get_parameter_value().string_value
        self.output_csv = self.get_parameter('output_csv').get_parameter_value().string_value
        self.buffer_size = self.get_parameter('buffer_size').get_parameter_value().integer_value
        self.auto_dump_on_shutdown = self.get_parameter('auto_dump_on_shutdown').get_parameter_value().bool_value

        self.get_logger().info(
            f"Recording LaserScan from {self.topic} (buffer_size={self.buffer_size or 'unlimited'})"
        )

        # Storage for scans (each item is a dict with metadata + full arrays)
        self.scans: List[Dict[str, Any]] = []

        # Subscribe with sensor data QoS
        self.sub = self.create_subscription(
            LaserScan, self.topic, self.scan_cb, qos_profile_sensor_data
        )

        # Service to dump CSV on demand
        self.dump_srv = self.create_service(Trigger, 'dump_csv', self.handle_dump_csv)

    def scan_cb(self, msg: LaserScan):
        # Copy data so it doesn't mutate under the hood
        scan_record = {
            'stamp_sec': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'frame_id': msg.header.frame_id,
            'angle_min': float(msg.angle_min),
            'angle_increment': float(msg.angle_increment),
            'range_min': float(msg.range_min),
            'range_max': float(msg.range_max),
            'ranges': list(msg.ranges),
            'intensities': list(msg.intensities) if msg.intensities else [],
        }

        # Append or maintain ring buffer
        self.scans.append(scan_record)
        if self.buffer_size > 0 and len(self.scans) > self.buffer_size:
            self.scans.pop(0)

    def handle_dump_csv(self, request, response):
        try:
            n_scans = len(self.scans)
            if n_scans == 0:
                response.success = False
                response.message = "No scans recorded yet."
                return response

            # Ensure directory exists
            out_path = os.path.abspath(self.output_csv)
            os.makedirs(os.path.dirname(out_path), exist_ok=True)

            # Write a long-format CSV: each row is one beam from one scan
            with open(out_path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow([
                    'scan_idx', 'beam_idx', 'stamp_sec',
                    'angle_rad', 'range_m', 'intensity',
                    'frame_id', 'range_min', 'range_max'
                ])
                for si, s in enumerate(self.scans):
                    angle = s['angle_min']
                    inc = s['angle_increment']
                    ranges = s['ranges']
                    intensities = s['intensities']
                    has_intensity = len(intensities) == len(ranges)
                    for bi, r in enumerate(ranges):
                        ang = angle + bi * inc
                        inten = intensities[bi] if has_intensity else 0.0
                        w.writerow([
                            si, bi, f"{s['stamp_sec']:.9f}",
                            f"{ang:.9f}", r, inten,
                            s['frame_id'], s['range_min'], s['range_max']
                        ])

            response.success = True
            response.message = f"Wrote {n_scans} scans to {out_path}"
            self.get_logger().info(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed to write CSV: {e}"
            self.get_logger().error(response.message)
        return response

    def destroy_node(self):
        # Optional auto-dump on shutdown
        if self.auto_dump_on_shutdown:
            # Call service logic directly for convenience
            class _R: pass
            dummy_req = _R()
            dummy_res = type('Res', (), {'success': False, 'message': ''})()
            self.handle_dump_csv(dummy_req, dummy_res)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ScanRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
