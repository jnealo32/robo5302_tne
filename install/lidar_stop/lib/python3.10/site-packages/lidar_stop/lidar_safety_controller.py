#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math

class LidarSafetyController(Node):
    def __init__(self):
        super().__init__('lidar_safety_controller')

        # Declare parameters
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('center_line_coords', 320) # x-cord of center of realsense image data
        self.declare_parameter('slow_distance', 1.5)  # [m] start slowing down
        self.declare_parameter('stop_distance', 1.2)  # [m] full stop
        self.declare_parameter('normal_speed', 0.15)   # [m/s] forward velocity
        self.declare_parameter('slow_speed', 0.15)     # [m/s] when slowing down

        # Get parameters
        self.scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self.slow_distance = self.get_parameter('slow_distance').get_parameter_value().double_value
        self.stop_distance = self.get_parameter('stop_distance').get_parameter_value().double_value
        self.normal_speed = self.get_parameter('normal_speed').get_parameter_value().double_value
        self.slow_speed = self.get_parameter('slow_speed').get_parameter_value().double_value
        
        
        # Publisher and subscriber
        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, 10)

        self.get_logger().info("✅ Lidar Safety Controller started. Listening to LIDAR and publishing velocity commands.")

    def scan_callback(self, msg: LaserScan):
        """Process LIDAR data and adjust rover speed."""
        all_ranges = [r for r in msg.ranges]

        print(len(all_ranges))
        
        used_ranges = []
        for r in msg.ranges[350:400]:
            if math.isfinite(r):
                used_ranges.append(r)
            else:
                used_ranges.append(999)
        
            
        # print(used_ranges)
        
        min_distance = min([r for r in used_ranges])
        #min_distance = min([msg.ranges[1:100]])[1]
        twist = Twist()

        if not min_distance:
            self.get_logger().warn("No valid LIDAR ranges detected!")
            return

        # Decision logic
        if min_distance <= self.stop_distance:
            twist.linear.x = 0.0
            self.get_logger().info(f"🟥 Stop: obstacle at {min_distance:.2f} m")
        elif min_distance <= self.slow_distance:
            twist.linear.x = self.slow_speed
            self.get_logger().info(f"🟨 Slowing: obstacle at {min_distance:.2f} m")
        else:
            twist.linear.x = self.normal_speed
            self.get_logger().info(f"🟩 Clear path: nearest obstacle {min_distance:.2f} m")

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
