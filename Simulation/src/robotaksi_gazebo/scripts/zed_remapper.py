#!/usr/bin/env python3
"""
zed_remapper: Simülasyondaki jenerik kamera/IMU topic'lerini gerçek aracın
ZED kamera topic isimlerine köprüler.

Gerçek araçta ZED stereo kamera /zed/zed_node/... isimlerinde yayın yapar ve
mevcut otonom node'lar (perception, simple_lane_follower, yolo_traffic_sign_detector)
doğrudan /zed/zed_node/left/image_rect_color gibi topic'lere abonedir.
Simülasyondaki kamera ise /zed_cam/stereo_camera/... isimlerindedir. Bu düğüm
aradaki isim farkını kapatır, böylece gerçek araç için yazılmış kod sim'de de
veri alır.

Tam haritalama (Topicler(1).txt ile eşleştirilmiş):
    --- Kamera görüntüleri ---
    /zed_cam/stereo_camera/left/image_raw       -> /zed/zed_node/left/image_rect_color
                                                 -> /zed/zed_node/rgb/image_rect_color
                                                 -> /zed/zed_node/left_raw/image_raw_color
                                                 -> /zed/zed_node/rgb_raw/image_raw_color
                                                 -> /zed/zed_node/stereo/image_rect_color
                                                 -> /zed/zed_node/stereo_raw/image_raw_color
    (gray dönüşümleri)                           -> /zed/zed_node/left_gray/image_rect_gray
                                                 -> /zed/zed_node/left_raw_gray/image_raw_gray
                                                 -> /zed/zed_node/rgb_gray/image_rect_gray
                                                 -> /zed/zed_node/rgb_raw_gray/image_raw_gray
    /zed_cam/stereo_camera/right/image_raw      -> /zed/zed_node/right/image_rect_color
                                                 -> /zed/zed_node/right_raw/image_raw_color
    (gray dönüşümleri)                           -> /zed/zed_node/right_gray/image_rect_gray
                                                 -> /zed/zed_node/right_raw_gray/image_raw_gray

    --- Camera info ---
    /zed_cam/stereo_camera/left/camera_info     -> /zed/zed_node/left/camera_info
                                                 -> /zed/zed_node/rgb/camera_info
                                                 -> /zed/zed_node/left_gray/camera_info
                                                 -> /zed/zed_node/left_raw/camera_info
                                                 -> /zed/zed_node/left_raw_gray/camera_info
                                                 -> /zed/zed_node/rgb_gray/camera_info
                                                 -> /zed/zed_node/rgb_raw/camera_info
                                                 -> /zed/zed_node/rgb_raw_gray/camera_info
                                                 -> /zed/zed_node/depth/camera_info
    /zed_cam/stereo_camera/right/camera_info    -> /zed/zed_node/right/camera_info
                                                 -> /zed/zed_node/right_gray/camera_info
                                                 -> /zed/zed_node/right_raw/camera_info
                                                 -> /zed/zed_node/right_raw_gray/camera_info

    --- IMU ---
    /imu/data                                    -> /zed/zed_node/imu/data
                                                 -> /zed/zed_node/imu/data_raw

    --- Periyodik sabit değerler ---
    /zed/zed_node/imu/mag           (MagneticField)
    /zed/zed_node/atm_press         (FluidPressure)
    /zed/zed_node/temperature/imu   (Temperature)
    /zed/zed_node/temperature/left  (Temperature)
    /zed/zed_node/temperature/right (Temperature)

    --- Odometri/Tracking (odom'dan) ---
    /zed/zed_node/odom                      (Odometry)
    /zed/zed_node/pose                      (PoseStamped)
    /zed/zed_node/pose/status               (zed_interfaces/PosTrackStatus)
    /zed/zed_node/pose_with_covariance      (PoseWithCovarianceStamped)
    /zed/zed_node/path_map                  (Path)
    /zed/zed_node/path_odom                 (Path)
    /zed/zed_node/point_cloud/cloud_registered (PointCloud2 — boş)
    /zed/zed_node/confidence/confidence_map (Image — boş mono8)

    --- Depth ---
    /zed/zed_node/depth/depth_registered    (Image — boş 32FC1)
    /zed/zed_node/depth/depth_info          (zed_interfaces/DepthInfoStamped)
    /zed/zed_node/disparity/disparity_image (DisparityImage — boş)

    --- Metadata ---
    /zed/joint_states               (JointState)
    /zed/plane                      (zed_interfaces/PlaneStamped)
    /zed/plane_marker               (boş Marker)
    /zed/robot_description          (String)
    /zed/zed_node/left_cam_imu_transform (TransformStamped)
"""
import numpy as np
import rclpy
from collections import deque
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import (
    Image, CameraInfo, Imu, MagneticField, FluidPressure, Temperature,
    JointState, PointCloud2, PointField,
)
from std_msgs.msg import Header, String
from geometry_msgs.msg import (
    PoseStamped, PoseWithCovarianceStamped, TransformStamped,
)
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
from stereo_msgs.msg import DisparityImage
from zed_interfaces.msg import DepthInfoStamped, PlaneStamped, PosTrackStatus


class ZedRemapper(Node):
    def __init__(self):
        super().__init__('zed_remapper')

        self.max_path_len = 500
        self.path_map_poses = deque(maxlen=self.max_path_len)
        self.path_odom_poses = deque(maxlen=self.max_path_len)

        # Sabit boyutlu dummy buffer cache (depth/confidence) — her karede
        # aynı boyutta `bytes()` alloc etmemek için önceden üretilir.
        self._depth_buf = None
        self._conf_buf = None
        self._img_key = None

        # Ortak header alanı
        self._zed_frame = 'zed_camera_link'

        # ==================== LEFT IMAGE publishers ====================
        self.left_rect_pub = self.create_publisher(
            Image, '/zed/zed_node/left/image_rect_color', 10)
        self.rgb_rect_pub = self.create_publisher(
            Image, '/zed/zed_node/rgb/image_rect_color', 10)
        self.left_raw_pub = self.create_publisher(
            Image, '/zed/zed_node/left_raw/image_raw_color', 10)
        self.rgb_raw_pub = self.create_publisher(
            Image, '/zed/zed_node/rgb_raw/image_raw_color', 10)
        self.stereo_pub = self.create_publisher(
            Image, '/zed/zed_node/stereo/image_rect_color', 10)
        self.stereo_raw_pub = self.create_publisher(
            Image, '/zed/zed_node/stereo_raw/image_raw_color', 10)

        # LEFT GRAY publishers
        self.left_gray_pub = self.create_publisher(
            Image, '/zed/zed_node/left_gray/image_rect_gray', 10)
        self.left_raw_gray_pub = self.create_publisher(
            Image, '/zed/zed_node/left_raw_gray/image_raw_gray', 10)
        self.rgb_gray_pub = self.create_publisher(
            Image, '/zed/zed_node/rgb_gray/image_rect_gray', 10)
        self.rgb_raw_gray_pub = self.create_publisher(
            Image, '/zed/zed_node/rgb_raw_gray/image_raw_gray', 10)

        # ==================== RIGHT IMAGE publishers ====================
        self.right_rect_pub = self.create_publisher(
            Image, '/zed/zed_node/right/image_rect_color', 10)
        self.right_raw_pub = self.create_publisher(
            Image, '/zed/zed_node/right_raw/image_raw_color', 10)

        # RIGHT GRAY publishers
        self.right_gray_pub = self.create_publisher(
            Image, '/zed/zed_node/right_gray/image_rect_gray', 10)
        self.right_raw_gray_pub = self.create_publisher(
            Image, '/zed/zed_node/right_raw_gray/image_raw_gray', 10)

        # ==================== LEFT CAMERA_INFO publishers ====================
        self.left_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/left/camera_info', 10)
        self.rgb_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/rgb/camera_info', 10)
        self.left_gray_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/left_gray/camera_info', 10)
        self.left_raw_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/left_raw/camera_info', 10)
        self.left_raw_gray_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/left_raw_gray/camera_info', 10)
        self.rgb_gray_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/rgb_gray/camera_info', 10)
        self.rgb_raw_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/rgb_raw/camera_info', 10)
        self.rgb_raw_gray_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/rgb_raw_gray/camera_info', 10)
        self.depth_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/depth/camera_info', 10)

        # ==================== RIGHT CAMERA_INFO publishers ====================
        self.right_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/right/camera_info', 10)
        self.right_gray_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/right_gray/camera_info', 10)
        self.right_raw_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/right_raw/camera_info', 10)
        self.right_raw_gray_ci_pub = self.create_publisher(
            CameraInfo, '/zed/zed_node/right_raw_gray/camera_info', 10)

        # ==================== IMU publishers ====================
        self.zed_imu_pub = self.create_publisher(
            Imu, '/zed/zed_node/imu/data', 10)
        self.zed_imu_raw_pub = self.create_publisher(
            Imu, '/zed/zed_node/imu/data_raw', 10)
        self.zed_imu_mag_pub = self.create_publisher(
            MagneticField, '/zed/zed_node/imu/mag', 10)

        # ==================== ZED sensor publishers ====================
        self.atm_press_pub = self.create_publisher(
            FluidPressure, '/zed/zed_node/atm_press', 10)
        self.temp_imu_pub = self.create_publisher(
            Temperature, '/zed/zed_node/temperature/imu', 10)
        self.temp_left_pub = self.create_publisher(
            Temperature, '/zed/zed_node/temperature/left', 10)
        self.temp_right_pub = self.create_publisher(
            Temperature, '/zed/zed_node/temperature/right', 10)

        # ==================== Odometry/Tracking publishers ====================
        self.zed_odom_pub = self.create_publisher(
            Odometry, '/zed/zed_node/odom', 10)
        self.zed_pose_pub = self.create_publisher(
            PoseStamped, '/zed/zed_node/pose', 10)
        self.zed_pose_status_pub = self.create_publisher(
            PosTrackStatus, '/zed/zed_node/pose/status', 10)
        self.zed_pose_cov_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/zed/zed_node/pose_with_covariance', 10)
        self.zed_path_map_pub = self.create_publisher(
            Path, '/zed/zed_node/path_map', 10)
        self.zed_path_odom_pub = self.create_publisher(
            Path, '/zed/zed_node/path_odom', 10)

        # ==================== Depth/PointCloud (dummy) ====================
        self.depth_pub = self.create_publisher(
            Image, '/zed/zed_node/depth/depth_registered', 10)
        self.depth_info_pub = self.create_publisher(
            DepthInfoStamped, '/zed/zed_node/depth/depth_info', 10)
        self.disparity_pub = self.create_publisher(
            DisparityImage, '/zed/zed_node/disparity/disparity_image', 10)
        self.cloud_pub = self.create_publisher(
            PointCloud2, '/zed/zed_node/point_cloud/cloud_registered', 10)
        self.confidence_pub = self.create_publisher(
            Image, '/zed/zed_node/confidence/confidence_map', 10)

        # ==================== Metadata publishers ====================
        self.joint_states_pub = self.create_publisher(
            JointState, '/zed/joint_states', 10)
        self.plane_pub = self.create_publisher(
            PlaneStamped, '/zed/plane', 10)
        self.plane_marker_pub = self.create_publisher(
            Marker, '/zed/plane_marker', 10)
        self.robot_desc_pub = self.create_publisher(
            String, '/zed/robot_description', 10)
        self.cam_imu_tf_pub = self.create_publisher(
            TransformStamped, '/zed/zed_node/left_cam_imu_transform', 10)

        # ==================== Subscribers ====================
        self.create_subscription(
            Image, '/zed_cam/stereo_camera/left/image_raw',
            self.left_image_cb, qos_profile_sensor_data)
        self.create_subscription(
            Image, '/zed_cam/stereo_camera/right/image_raw',
            self.right_image_cb, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/zed_cam/stereo_camera/left/camera_info',
            self.left_ci_cb, qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, '/zed_cam/stereo_camera/right/camera_info',
            self.right_ci_cb, qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odom', self.odom_cb, 10)

        # Periyodik timer'lar
        self.create_timer(0.1, self.periodic_sensor_cb)     # 10 Hz
        self.create_timer(1.0, self.periodic_metadata_cb)   # 1 Hz

        self.get_logger().info(
            'zed_remapper baslatildi: /zed_cam/* -> /zed/zed_node/* (tam topic seti)')

    # ==================== Yardımcı: BGR -> mono8 gray dönüşümü ====================
    def _bgr_to_gray(self, msg: Image) -> Image:
        """BGR8/RGB8 Image mesajını mono8'e dönüştürür (basit luminance)."""
        gray = Image()
        gray.header = msg.header
        gray.height = msg.height
        gray.width = msg.width
        gray.encoding = 'mono8'
        gray.is_bigendian = msg.is_bigendian
        gray.step = msg.width

        if msg.encoding in ('rgb8', 'bgr8') and len(msg.data) >= msg.height * msg.width * 3:
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            if msg.encoding == 'rgb8':
                gray_arr = (0.299 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.114 * arr[:, :, 2])
            else:  # bgr8
                gray_arr = (0.114 * arr[:, :, 0] + 0.587 * arr[:, :, 1] + 0.299 * arr[:, :, 2])
            gray.data = gray_arr.astype(np.uint8).tobytes()
        else:
            # Bilinmeyen encoding — boş mono8 gönder
            gray.data = bytes(msg.height * msg.width)

        return gray

    # ==================== Image Callbacks ====================
    def left_image_cb(self, msg: Image):
        # Color varyantları (doğrudan remap)
        self.left_rect_pub.publish(msg)
        self.rgb_rect_pub.publish(msg)
        self.left_raw_pub.publish(msg)
        self.rgb_raw_pub.publish(msg)
        self.stereo_pub.publish(msg)
        self.stereo_raw_pub.publish(msg)

        # Gray varyantları (tek dönüşüm, 4 pub'a paylaş)
        gray = self._bgr_to_gray(msg)
        self.left_gray_pub.publish(gray)
        self.left_raw_gray_pub.publish(gray)
        self.rgb_gray_pub.publish(gray)
        self.rgb_raw_gray_pub.publish(gray)

        # Dummy depth/confidence buffer'larını yalnızca boyut değişince üret
        key = (msg.height, msg.width)
        if key != self._img_key:
            self._depth_buf = bytes(key[0] * key[1] * 4)
            self._conf_buf = bytes([255]) * (key[0] * key[1])
            self._img_key = key

        # Dummy depth (32FC1, tüm pikseller 0)
        depth = Image()
        depth.header = msg.header
        depth.height = msg.height
        depth.width = msg.width
        depth.encoding = '32FC1'
        depth.is_bigendian = 0
        depth.step = msg.width * 4
        depth.data = self._depth_buf
        self.depth_pub.publish(depth)

        # Dummy confidence map (mono8, tüm pikseller 255 = yüksek güven)
        conf = Image()
        conf.header = msg.header
        conf.height = msg.height
        conf.width = msg.width
        conf.encoding = 'mono8'
        conf.is_bigendian = 0
        conf.step = msg.width
        conf.data = self._conf_buf
        self.confidence_pub.publish(conf)

    def right_image_cb(self, msg: Image):
        self.right_rect_pub.publish(msg)
        self.right_raw_pub.publish(msg)

        gray = self._bgr_to_gray(msg)
        self.right_gray_pub.publish(gray)
        self.right_raw_gray_pub.publish(gray)

    # ==================== Camera Info Callbacks ====================
    def left_ci_cb(self, msg: CameraInfo):
        self.left_ci_pub.publish(msg)
        self.rgb_ci_pub.publish(msg)
        self.left_gray_ci_pub.publish(msg)
        self.left_raw_ci_pub.publish(msg)
        self.left_raw_gray_ci_pub.publish(msg)
        self.rgb_gray_ci_pub.publish(msg)
        self.rgb_raw_ci_pub.publish(msg)
        self.rgb_raw_gray_ci_pub.publish(msg)
        self.depth_ci_pub.publish(msg)
        self.depth_info_pub.publish(DepthInfoStamped())

    def right_ci_cb(self, msg: CameraInfo):
        self.right_ci_pub.publish(msg)
        self.right_gray_ci_pub.publish(msg)
        self.right_raw_ci_pub.publish(msg)
        self.right_raw_gray_ci_pub.publish(msg)

    # ==================== IMU Callback ====================
    def imu_cb(self, msg: Imu):
        self.zed_imu_pub.publish(msg)
        self.zed_imu_raw_pub.publish(msg)

    # ==================== Odometry Callback ====================
    def odom_cb(self, msg: Odometry):
        # /zed/zed_node/odom
        self.zed_odom_pub.publish(msg)

        # /zed/zed_node/pose
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.zed_pose_pub.publish(pose)

        # The simulator has no ZED SDK tracking state; preserve the real type.
        self.zed_pose_status_pub.publish(PosTrackStatus())

        # /zed/zed_node/pose_with_covariance
        pose_cov = PoseWithCovarianceStamped()
        pose_cov.header = msg.header
        pose_cov.pose = msg.pose
        self.zed_pose_cov_pub.publish(pose_cov)

        # Path birikimi (deque — maxlen otomatik taşar)
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = msg.pose.pose

        self.path_odom_poses.append(ps)
        self.path_map_poses.append(ps)

        # /zed/zed_node/path_odom
        path_odom = Path()
        path_odom.header = msg.header
        path_odom.poses = list(self.path_odom_poses)
        self.zed_path_odom_pub.publish(path_odom)

        # /zed/zed_node/path_map
        path_map = Path()
        path_map.header = msg.header
        path_map.header.frame_id = 'map'
        path_map.poses = list(self.path_map_poses)
        self.zed_path_map_pub.publish(path_map)

        # Dummy PointCloud2 (boş)
        pc = PointCloud2()
        pc.header = msg.header
        pc.height = 1
        pc.width = 0
        pc.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        pc.point_step = 16
        pc.row_step = 0
        pc.is_dense = True
        self.cloud_pub.publish(pc)

        # Dummy DisparityImage
        disp = DisparityImage()
        disp.header = msg.header
        self.disparity_pub.publish(disp)

    # ==================== Periyodik sensör değerleri (10 Hz) ====================
    def periodic_sensor_cb(self):
        now = self.get_clock().now().to_msg()

        # ZED IMU manyetik alan
        mag = MagneticField()
        mag.header.stamp = now
        mag.header.frame_id = self._zed_frame
        mag.magnetic_field.x = 25.0e-6
        mag.magnetic_field.y = 2.0e-6
        mag.magnetic_field.z = 40.0e-6
        self.zed_imu_mag_pub.publish(mag)

        # Atmosfer basıncı
        press = FluidPressure()
        press.header.stamp = now
        press.header.frame_id = self._zed_frame
        press.fluid_pressure = 1013.25  # hPa (ZED SDK hPa cinsinden yayınlar)
        self.atm_press_pub.publish(press)

        # Sıcaklıklar
        for pub in (self.temp_imu_pub, self.temp_left_pub, self.temp_right_pub):
            temp = Temperature()
            temp.header.stamp = now
            temp.header.frame_id = self._zed_frame
            temp.temperature = 42.0  # tipik ZED çalışma sıcaklığı
            temp.variance = 1.0
            pub.publish(temp)

    # ==================== Periyodik metadata (1 Hz) ====================
    def periodic_metadata_cb(self):
        now = self.get_clock().now().to_msg()

        # /zed/joint_states
        js = JointState()
        js.header.stamp = now
        js.name = ['zed_left_camera_joint', 'zed_right_camera_joint']
        js.position = [0.0, 0.0]
        self.joint_states_pub.publish(js)

        # The simulator has no plane detector; preserve the real type.
        self.plane_pub.publish(PlaneStamped())

        # /zed/plane_marker (boş marker)
        pm = Marker()
        pm.header.stamp = now
        pm.header.frame_id = self._zed_frame
        pm.type = Marker.CUBE
        pm.action = Marker.DELETE
        self.plane_marker_pub.publish(pm)

        # /zed/robot_description
        desc = String()
        desc.data = '<robot name="zed"><link name="zed_camera_link"/></robot>'
        self.robot_desc_pub.publish(desc)

        # /zed/zed_node/left_cam_imu_transform
        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = 'zed_camera_link'
        tf.child_frame_id = 'zed_imu_link'
        tf.transform.rotation.w = 1.0
        self.cam_imu_tf_pub.publish(tf)


def main(args=None):
    rclpy.init(args=args)
    node = ZedRemapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
