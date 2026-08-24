#!/usr/bin/env python3
"""
sim_xsens: Gerçek aracın Xsens MTi-G-710 sensörünün alt topic'lerini simüle eder.

Gerçek araçta xsens_mti_driver aşağıdaki topic'leri yayınlar:
    /imu/data              (sensor_msgs/Imu)           — zaten Gazebo IMU plugin'i üretiyor
    /imu/acceleration      (geometry_msgs/Vector3Stamped) — lineer ivme
    /imu/angular_velocity  (geometry_msgs/Vector3Stamped) — açısal hız
    /imu/dq                (geometry_msgs/QuaternionStamped) — delta quaternion
    /imu/dv                (geometry_msgs/Vector3Stamped) — delta velocity
    /imu/mag               (sensor_msgs/MagneticField) — manyetik alan
    /imu/time_ref          (sensor_msgs/TimeReference)  — sensör zaman referansı
    /pressure              (sensor_msgs/FluidPressure)  — barometrik basınç
    /temperature           (sensor_msgs/Temperature)    — ortam sıcaklığı

Bu düğüm Gazebo'nun /imu/data topic'ini dinleyip eksik alt topic'leri türetir.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField, FluidPressure, Temperature, TimeReference
from geometry_msgs.msg import Vector3Stamped, QuaternionStamped
from builtin_interfaces.msg import Time


class SimXsens(Node):
    def __init__(self):
        super().__init__('sim_xsens')

        # Son alınan IMU verisi (delta hesabı için)
        self.prev_orientation = None
        self.prev_linear_vel = [0.0, 0.0, 0.0]

        # ---- Publisher'lar (Xsens alt topic'leri) ----
        self.accel_pub = self.create_publisher(
            Vector3Stamped, '/imu/acceleration', 10)
        self.angvel_pub = self.create_publisher(
            Vector3Stamped, '/imu/angular_velocity', 10)
        self.dq_pub = self.create_publisher(
            QuaternionStamped, '/imu/dq', 10)
        self.dv_pub = self.create_publisher(
            Vector3Stamped, '/imu/dv', 10)
        self.mag_pub = self.create_publisher(
            MagneticField, '/imu/mag', 10)
        self.timeref_pub = self.create_publisher(
            TimeReference, '/imu/time_ref', 10)
        self.pressure_pub = self.create_publisher(
            FluidPressure, '/pressure', 10)
        self.temperature_pub = self.create_publisher(
            Temperature, '/temperature', 10)

        # ---- Subscriber (Gazebo IMU) ----
        self.create_subscription(
            Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)

        # Sabit değerler için periyodik timer (basınç, sıcaklık, mag, time_ref)
        self.create_timer(0.1, self.periodic_cb)  # 10 Hz

        self.get_logger().info(
            'sim_xsens baslatildi: /imu/* alt topic\'leri yayinlaniyor.')

    def imu_cb(self, msg: Imu):
        stamp = msg.header.stamp
        frame_id = msg.header.frame_id

        # /imu/acceleration
        accel = Vector3Stamped()
        accel.header.stamp = stamp
        accel.header.frame_id = frame_id
        accel.vector = msg.linear_acceleration
        self.accel_pub.publish(accel)

        # /imu/angular_velocity
        angvel = Vector3Stamped()
        angvel.header.stamp = stamp
        angvel.header.frame_id = frame_id
        angvel.vector = msg.angular_velocity
        self.angvel_pub.publish(angvel)

        # /imu/dq — delta quaternion (fark yaklaşık kimlik kuaterniyonu, düşük dt'de)
        dq = QuaternionStamped()
        dq.header.stamp = stamp
        dq.header.frame_id = frame_id
        # Basitleştirilmiş: anlık oryantasyonu delta olarak yayınla
        # Gerçek Xsens'te bu örnekler arası fark quaternion'u olur
        dq.quaternion.w = 1.0
        dq.quaternion.x = msg.angular_velocity.x * 0.02  # ~50Hz → dt≈0.02
        dq.quaternion.y = msg.angular_velocity.y * 0.02
        dq.quaternion.z = msg.angular_velocity.z * 0.02
        self.dq_pub.publish(dq)

        # /imu/dv — delta velocity (ivme × dt)
        dv = Vector3Stamped()
        dv.header.stamp = stamp
        dv.header.frame_id = frame_id
        dv.vector.x = msg.linear_acceleration.x * 0.02
        dv.vector.y = msg.linear_acceleration.y * 0.02
        dv.vector.z = msg.linear_acceleration.z * 0.02
        self.dv_pub.publish(dv)

    def periodic_cb(self):
        now = self.get_clock().now().to_msg()

        # /imu/mag — sabit manyetik alan (İstanbul civarı yaklaşık değerler, µT)
        mag = MagneticField()
        mag.header.stamp = now
        mag.header.frame_id = 'imu_link'
        mag.magnetic_field.x = 25.0e-6   # ~25 µT kuzey
        mag.magnetic_field.y = 2.0e-6    # ~2 µT doğu
        mag.magnetic_field.z = 40.0e-6   # ~40 µT aşağı
        self.mag_pub.publish(mag)

        # /imu/time_ref
        tref = TimeReference()
        tref.header.stamp = now
        tref.header.frame_id = 'imu_link'
        tref.time_ref = now
        tref.source = 'xsens_sim'
        self.timeref_pub.publish(tref)

        # /pressure — standart atmosfer basıncı (Pa)
        press = FluidPressure()
        press.header.stamp = now
        press.header.frame_id = 'imu_link'
        press.fluid_pressure = 101325.0
        press.variance = 100.0
        self.pressure_pub.publish(press)

        # /temperature — ortam sıcaklığı (°C)
        temp = Temperature()
        temp.header.stamp = now
        temp.header.frame_id = 'imu_link'
        temp.temperature = 25.0
        temp.variance = 1.0
        self.temperature_pub.publish(temp)


def main(args=None):
    rclpy.init(args=args)
    node = SimXsens()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
