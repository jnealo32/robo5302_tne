#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class LidarSafetyController(Node):
    def __init__(self):
        super().__init__('lidar_safety_controller')

        self.latest_linear_x = 0.0
        self.last_vision_stamp = self.get_clock().now()
                
        # ---------------- Parameters ----------------
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('color_center_topic', '/color_center')

        # LIDAR speed logic
        self.declare_parameter('slow_distance', 1)  # [m]
        self.declare_parameter('stop_distance', 0.8)  # [m]
        self.declare_parameter('normal_speed', 0.12)  # [m/s]
        self.declare_parameter('slow_speed', 0.12)    # [m/s]

        # Vision steering logic
        self.declare_parameter('center_line_coords', 320)   # desired image center x (px)
        self.declare_parameter('kp_ang_per_px', 0.005)      # rad/s per pixel error
        self.declare_parameter('deadband_px', 20)           # pixels
        self.declare_parameter('max_ang_vel', 1.6)          # rad/s clamp
        self.declare_parameter('vision_timeout_sec', 1.0)   # zero out if stale
        
        self.declare_parameter('publish_rate_hz', 20.0)  # fixed cmd_vel publish rate

        # ---------------- Get parameters ----------------
        self.scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self.color_center_topic = self.get_parameter('color_center_topic').get_parameter_value().string_value

        self.slow_distance = self.get_parameter('slow_distance').get_parameter_value().double_value
        self.stop_distance = self.get_parameter('stop_distance').get_parameter_value().double_value
        self.normal_speed = self.get_parameter('normal_speed').get_parameter_value().double_value
        self.slow_speed = self.get_parameter('slow_speed').get_parameter_value().double_value

        self.center_line = int(self.get_parameter('center_line_coords').get_parameter_value().integer_value)
        self.kp_ang = self.get_parameter('kp_ang_per_px').get_parameter_value().double_value
        self.deadband_px = int(self.get_parameter('deadband_px').get_parameter_value().integer_value)
        self.max_ang = self.get_parameter('max_ang_vel').get_parameter_value().double_value
        self.vision_timeout = self.get_parameter('vision_timeout_sec').get_parameter_value().double_value
        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        # ---------------- State ----------------
        self.latest_ang_z = 0.0           # computed from vision
        self.last_vision_stamp = self.get_clock().now()

        # ---------------- Pub/Sub ----------------
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        # LIDAR subscriber (reliable is fine; or BEST_EFFORT if sensor bridge)
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, 10)

        # Vision subscriber (sensor-like QoS is okay)
        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.color_sub = self.create_subscription(
            Int32MultiArray, self.color_center_topic, self.color_center_callback, qos_rel
        )
        
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self._publish_cmd)


        self.get_logger().info("✅ Lidar Safety Controller started (linear.x from LIDAR, angular.z from vision).")

    # ---------------- Vision callback: updates ONLY angular.z ----------------
    def color_center_callback(self, msg: Int32MultiArray):
        data = msg.data
        if len(data) < 2:
            return

        cx, cy = int(data[0]), int(data[1])

        # If publisher signals "not found"
        if cx < 0 or cy < 0:
            self.latest_ang_z = 0.0
            self.last_vision_stamp = self.get_clock().now()
            return

        # Pixel error from desired center
        err_px = cx - self.center_line

        # Deadband
        if abs(err_px) <= self.deadband_px:
            ang_z = 0.0
        else:
            ang_z = self.kp_ang * float(err_px)

        # Clamp
        if ang_z > self.max_ang:
            ang_z = self.max_ang
        elif ang_z < -self.max_ang:
            ang_z = -self.max_ang

        self.latest_ang_z = ang_z
        self.last_vision_stamp = self.get_clock().now()

        # Optional: debug
        # self.get_logger().debug(f"cx={cx} err_px={err_px} ang_z={ang_z:.3f}")

    # ---------------- LIDAR callback: sets ONLY linear.x, publishes Twist ----------------
    def scan_callback(self, msg: LaserScan):
        # Choose a sector (example 350:400); adjust to your mounting/heading
        used_ranges = []
        for r in msg.ranges[350:400]:
            used_ranges.append(r if math.isfinite(r) else float('inf'))

        min_distance = min(used_ranges) if used_ranges else float('inf')

        twist = Twist()

        # Linear speed logic from LIDAR
        if min_distance <= self.stop_distance:
            self.latest_linear_x = 0.0
            self.get_logger().info(f"🟥 Stop: obstacle at {min_distance:.2f} m")
        elif min_distance <= self.slow_distance:
            self.latest_linear_x = self.slow_speed
            self.get_logger().info(f"🟨 Slow: obstacle at {min_distance:.2f} m")
        else:
            self.latest_linear_x = self.normal_speed
            self.get_logger().info(f"🟩 Clear: nearest obstacle {min_distance:.2f} m")

    def _publish_cmd(self):
        twist = Twist()
        
        twist.linear.x = self.latest_linear_x
        
        age = (self.get_clock().now() - self.last_vision_stamp).nanoseconds * 1e-9
        twist.angular.z = self.latest_ang_z if age <= self.vision_timeout else 0.0
        
        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = LidarSafetyController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down LIDAR safety controller.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
