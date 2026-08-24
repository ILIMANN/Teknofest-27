#!/usr/bin/env python3
"""
sim_velodyne: Gazebo'nun 2D LaserScan verisini 3D PointCloud2'ye dönüştürüp
gerçek araçtaki Velodyne topic isimlerinde yayınlar.

Gerçek araçta Velodyne VLP-16 şu topic'leri üretir:
    /velodyne_points   (sensor_msgs/PointCloud2)  — 3D nokta bulutu
    /velodyne_packets  (velodyne_msgs/VelodyneScan) — ham paketler (driver seviyesi)

Simülasyonda Gazebo ray plugin'i /scan (LaserScan) üretir. Bu düğüm:
    1. /scan → /velodyne_points dönüşümü yapar (LaserScan → PointCloud2, tek halka)
    2. /velodyne_packets dummy olarak boş yayınlar (kullanılmıyor)
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_srvs.srv import SetBool
from velodyne_msgs.msg import VelodyneScan


class SimVelodyne(Node):
    def __init__(self):
        super().__init__('sim_velodyne')

        self.enabled = True
        self.declare_parameter('velodyne_enabled', True)
        # The 2D scan has no vertical coordinate. Emit a representative return
        # below the LiDAR so real-vehicle height filters can be tested in Gazebo.
        self.declare_parameter('point_z', -0.40)
        self.enabled = self.get_parameter('velodyne_enabled').value
        self.point_z = float(self.get_parameter('point_z').value)

        self.points_pub = self.create_publisher(
            PointCloud2, '/velodyne_points', 10)
        self.packets_pub = self.create_publisher(
            VelodyneScan, '/velodyne_packets', 10)

        self.create_subscription(
            LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)

        # Aç/kapa servisi: ros2 service call /velodyne/set_enabled std_srvs/srv/SetBool "{data: false}"
        self.enable_srv = self.create_service(
            SetBool, '/velodyne/set_enabled', self.set_enabled_cb)

        self.get_logger().info(
            'sim_velodyne baslatildi: /scan -> /velodyne_points donusumu '
            f'aktif (point_z={self.point_z:.2f}m).')

    def set_enabled_cb(self, request, response):
        """Velodyne emülasyonunu açar/kapatır."""
        self.enabled = request.data
        state = 'ACIK' if self.enabled else 'KAPALI'
        self.get_logger().info(f'Velodyne {state} (scan_cb yayinlari durdu/calisti).')
        response.success = True
        response.message = f'velodyne {state}'
        return response

    def scan_cb(self, msg: LaserScan):
        """LaserScan → PointCloud2 (XYZ + intensity, synthetic vertical return)."""
        if not self.enabled:
            return
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        valid = (ranges >= msg.range_min) & (ranges <= msg.range_max)
        n = int(valid.sum())
        if n == 0:
            pc = PointCloud2()
            pc.header = msg.header
            pc.header.frame_id = 'base_scan'
            pc.height = 1
            pc.width = 0
            pc.point_step = 16
            pc.row_step = 0
            pc.is_dense = True
            self.points_pub.publish(pc)
        else:
            r = ranges[valid]
            angles = np.arange(msg.angle_min, msg.angle_min + len(msg.ranges) * msg.angle_increment,
                               msg.angle_increment, dtype=np.float32)[valid]
            pts = np.empty((n, 4), dtype=np.float32)
            pts[:, 0] = r * np.cos(angles)
            pts[:, 1] = r * np.sin(angles)
            pts[:, 2] = self.point_z
            if msg.intensities and len(msg.intensities) == len(msg.ranges):
                pts[:, 3] = np.asarray(msg.intensities, dtype=np.float32)[valid]
            else:
                pts[:, 3] = 0.0

            pc = PointCloud2()
            pc.header = msg.header
            pc.header.frame_id = 'base_scan'  # velodyne frame'i ile eşleşsin
            pc.height = 1
            pc.width = n
            pc.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
                PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            pc.is_bigendian = False
            pc.point_step = 16
            pc.row_step = 16 * n
            pc.data = pts.tobytes()
            pc.is_dense = True
            self.points_pub.publish(pc)

        # Simulated driver-level scan with no raw UDP packets.
        pkt = VelodyneScan()
        pkt.header = msg.header
        self.packets_pub.publish(pkt)


def main(args=None):
    rclpy.init(args=args)
    node = SimVelodyne()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
