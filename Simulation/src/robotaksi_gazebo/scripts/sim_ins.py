#!/usr/bin/env python3
"""
sim_ins: Gerçek aracın Xsens GNSS/INS çıkışını simüle eder.

Gerçek araçta `/gnss`, `/filter/positionlla`, `/filter/quaternion`,
`/filter/velocity`, `/filter/twist` topic'leri yayınlanır. Simülasyonda
gazebo `/gps/data`, `/imu/data` ve pasif odometri plugin'i `/odom` üretir; bu
düğüm bunları gerçek araçla aynı isimlere köprüler.

Haritalama:
    /gps/data   -> /gnss                       (sensor_msgs/NavSatFix)
    /gps/data   -> /filter/positionlla         (geometry_msgs/Vector3Stamped)
    /imu/data   -> /filter/quaternion          (geometry_msgs/QuaternionStamped)
    /odom       -> /filter/velocity            (geometry_msgs/Vector3Stamped)
    /odom       -> /filter/twist               (geometry_msgs/TwistStamped)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import (
    QuaternionStamped,
    TwistStamped,
    Vector3Stamped,
)


class SimIns(Node):
    def __init__(self):
        super().__init__('sim_ins')

        # ---- Publisher'lar (gerçek araç isimleri) ----
        self.gnss_pub = self.create_publisher(NavSatFix, '/gnss', 10)
        self.positionlla_pub = self.create_publisher(
            Vector3Stamped, '/filter/positionlla', 10)
        self.quat_pub = self.create_publisher(
            QuaternionStamped, '/filter/quaternion', 10)
        self.vel_pub = self.create_publisher(
            Vector3Stamped, '/filter/velocity', 10)
        self.twist_pub = self.create_publisher(
            TwistStamped, '/filter/twist', 10)
        self.free_accel_pub = self.create_publisher(
            Vector3Stamped, '/filter/free_acceleration', 10)

        # ---- Subscriber'lar (simülasyon kaynakları, best_effort) ----
        self.create_subscription(
            NavSatFix, '/gps/data', self.gps_cb, qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10)

        self.get_logger().info(
            'sim_ins baslatildi: /gnss + /filter/* yayinlaniyor.')

    def gps_cb(self, msg: NavSatFix):
        self.gnss_pub.publish(msg)

        position = Vector3Stamped()
        position.header = msg.header
        position.vector.x = msg.latitude
        position.vector.y = msg.longitude
        position.vector.z = msg.altitude
        self.positionlla_pub.publish(position)

    def imu_cb(self, msg: Imu):
        q = QuaternionStamped()
        q.header = msg.header
        q.quaternion = msg.orientation
        self.quat_pub.publish(q)

        # /filter/free_acceleration — yerçekimi çıkarılmış serbest ivme
        fa = Vector3Stamped()
        fa.header = msg.header
        fa.vector.x = msg.linear_acceleration.x
        fa.vector.y = msg.linear_acceleration.y
        fa.vector.z = msg.linear_acceleration.z - 9.81
        self.free_accel_pub.publish(fa)

    def odom_cb(self, msg: Odometry):
        vel = Vector3Stamped()
        vel.header = msg.header
        vel.vector = msg.twist.twist.linear
        self.vel_pub.publish(vel)

        tw = TwistStamped()
        tw.header = msg.header
        tw.twist = msg.twist.twist
        self.twist_pub.publish(tw)


def main(args=None):
    rclpy.init(args=args)
    node = SimIns()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
