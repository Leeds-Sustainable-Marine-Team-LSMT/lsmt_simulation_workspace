#!/usr/bin/env python3
"""Publish nav_msgs/Odometry on /odom from GPS (NavSatFix) and IMU (Imu)."""

import math
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix


R_EARTH = 6378137.0


class PoseToOdomNode(Node):
    """Converts GPS + IMU into local ENU pose and body-frame twist on /odom."""

    def __init__(self) -> None:
        super().__init__('pose_to_odom')

        self.declare_parameter('gps_topic', '/wamv/sensors/gps/gps/fix')
        self.declare_parameter('imu_topic', '/wamv/sensors/imu/imu/data')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('vel_alpha', 0.3)

        gps_topic = self.get_parameter('gps_topic').get_parameter_value().string_value
        imu_topic = self.get_parameter('imu_topic').get_parameter_value().string_value
        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        alpha = self.get_parameter('vel_alpha').get_parameter_value().double_value
        self.vel_alpha = min(1.0, max(1e-3, alpha))

        # GPS origin & local ENU state
        self.has_gps = False
        self.lat0 = 0.0
        self.lon0 = 0.0
        self.cos_lat0 = 1.0
        self.x = 0.0
        self.y = 0.0
        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_t = None

        # IMU state
        self.has_imu = False
        self.orientation = None
        self.psi = 0.0
        self.wz = 0.0

        # Smoothed body-frame linear velocity
        self.vx = 0.0
        self.vy = 0.0
        self.logged_first_odom = False

        self.odom_pub = self.create_publisher(Odometry, odom_topic, 10)
        self.create_subscription(NavSatFix, gps_topic, self._gps_cb, 10)
        self.create_subscription(Imu, imu_topic, self._imu_cb, 10)

        self.get_logger().info(
            f'pose_to_odom started | gps: {gps_topic} | imu: {imu_topic} | '
            f'odom: {odom_topic} | vel_alpha: {self.vel_alpha:.2f}'
        )

    def _imu_cb(self, msg: Imu) -> None:
        q = msg.orientation
        self.orientation = q
        self.psi = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        self.wz = msg.angular_velocity.z
        self.has_imu = True

        if not self.has_gps:
            return

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'wamv/base_link'

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation = self.orientation

        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz

        self.odom_pub.publish(odom)

        if not self.logged_first_odom:
            self.get_logger().info('Publishing live /odom from GPS + IMU.')
            self.logged_first_odom = True

    def _gps_cb(self, msg: NavSatFix) -> None:
        if math.isnan(msg.latitude) or math.isnan(msg.longitude):
            return

        stamp_s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if not self.has_gps:
            self.lat0 = msg.latitude
            self.lon0 = msg.longitude
            self.cos_lat0 = math.cos(math.radians(self.lat0))
            self.x = 0.0
            self.y = 0.0
            self.prev_x = 0.0
            self.prev_y = 0.0
            self.prev_t = stamp_s
            self.has_gps = True
            self.get_logger().info(
                f'GPS origin locked: lat={self.lat0:.6f}, lon={self.lon0:.6f}'
            )
            return

        self.x = math.radians(msg.longitude - self.lon0) * R_EARTH * self.cos_lat0
        self.y = math.radians(msg.latitude - self.lat0) * R_EARTH

        dt = stamp_s - self.prev_t
        if dt <= 1e-4:
            return
        if dt > 2.0:
            self.prev_t = stamp_s
            self.prev_x = self.x
            self.prev_y = self.y
            self.vx = 0.0
            self.vy = 0.0
            return

        vx_enu = (self.x - self.prev_x) / dt
        vy_enu = (self.y - self.prev_y) / dt

        cos_p = math.cos(self.psi)
        sin_p = math.sin(self.psi)
        vx_raw = cos_p * vx_enu + sin_p * vy_enu
        vy_raw = -sin_p * vx_enu + cos_p * vy_enu

        a = self.vel_alpha
        self.vx = a * vx_raw + (1.0 - a) * self.vx
        self.vy = a * vy_raw + (1.0 - a) * self.vy

        self.prev_t = stamp_s
        self.prev_x = self.x
        self.prev_y = self.y


def main() -> int:
    rclpy.init()
    node = PoseToOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
