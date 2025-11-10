#!/usr/bin/env python3
# imu_to_odom.py
# Minimal ROS2 node to publish Odometry and tf from an IMU.
# - Publishes orientation from IMU into nav_msgs/Odometry
# - Broadcasts odom -> base_link tf using orientation only (no reliable X/Y from IMU)
# - Optional: naive forward velocity estimation (OFF by default)

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from geometry_msgs.msg import Vector3Stamped
import tf_transformations
from tf2_ros import TransformBroadcaster
import math
import time

def quat_to_yaw(q: Quaternion) -> float:
    # convert quaternion to yaw (radians)
    return tf_transformations.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]

class ImuToOdom(Node):
    def __init__(self):
        super().__init__('imu_to_odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('publish_rate', 50.0)      # Hz
        self.declare_parameter('naive_velocity_enabled', False)  # if True attempt simple forward velocity
        self.declare_parameter('naive_velocity', 0.0)     # default forward velocity m/s if enabled

        self.base_frame = self.get_parameter('base_frame').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.rate_hz = float(self.get_parameter('publish_rate').value)
        self.naive_velocity_enabled = bool(self.get_parameter('naive_velocity_enabled').value)
        self.naive_velocity = float(self.get_parameter('naive_velocity').value)

        self.imu_sub = self.create_subscription(Vector3Stamped, '/imu/gyro', self.imu_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # pose state (we will only reliably keep orientation)
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0
        self.last_time = self.get_clock().now()

        self.get_logger().info('imu_to_odom started: publishing {} -> {}'.format(self.odom_frame, self.base_frame))

        # periodic timer to republish last odom/tf in case IMU messages are irregular
        self.timer = self.create_timer(1.0 / self.rate_hz, self.publish_state)

    def imu_cb(self, msg):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9 if self.last_time else 0.0
        self.last_time = now

        # Print debug info to see what we are getting
        try:
            wz = msg.vector.z
            print(f"[DEBUG] Received angular velocity z: {wz:.6f} rad/s")
        except AttributeError:
            print("[WARNING] msg.vector.z not found in incoming message!")
            wz = 0.0

        # Integrate yaw
        self.curr_yaw += wz * dt

        # Optional naive forward position
        if self.naive_velocity_enabled:
            v_forward = self.naive_velocity
            self.curr_x += v_forward * math.cos(self.curr_yaw) * dt
            self.curr_y += v_forward * math.sin(self.curr_yaw) * dt

        self.publish_state()


    def publish_state(self):
        # build Odometry message
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        # pose (we only trust orientation from IMU)
        odom.pose.pose.position.x = self.curr_x
        odom.pose.pose.position.y = self.curr_y
        odom.pose.pose.position.z = 0.0
        q = tf_transformations.quaternion_from_euler(0.0, 0.0, self.curr_yaw)
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]

        # velocities: if naive_velocity_enabled, set linear.x; otherwise zero
        if self.naive_velocity_enabled:
            odom.twist.twist.linear.x = self.naive_velocity
            odom.twist.twist.angular.z = 0.0
        else:
            odom.twist.twist.linear.x = 0.0
            odom.twist.twist.angular.z = 0.0

        self.odom_pub.publish(odom)

        # publish transform odom -> base_link
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.curr_x
        t.transform.translation.y = self.curr_y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = ImuToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

