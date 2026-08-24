#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import inputs
import time
import threading
import numpy as np
from can_msgs.msg import Frame  
from smart_can_msgs.msg import Rcunittoomux, Rcthrtdata, Autonomousbrakepedalcontrol, Autonomoushbmotorcontrol, Autonomoussteeringmotcontrol
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool


class Gamepad(Node):

    def __init__(self):
        super().__init__('cmd_gamepad_node')
        
        self.emergency_stop = True
        self.speed = 0.0
        self.joy_stick_standby_value = 128

        self.boom_angle = self.joy_stick_standby_value
        self.arm_angle = self.joy_stick_standby_value
        self.bucket_angle = self.joy_stick_standby_value
        self.swing_angle = self.joy_stick_standby_value
        self.boom2_angle = self.joy_stick_standby_value
        self.left_traveller = self.joy_stick_standby_value
        self.right_traveller = self.joy_stick_standby_value

        self.number_of_control_state = 7

        self.game_pad_max_value = 32767
        
        self.abs_ry_counter = 0  # Counter for ABS_RY button
        self.abs_ry_counter_old = 0

        self.monitor_thread = threading.Thread(target=self.monitor_gamepad, args=())
        self.monitor_thread.daemon = True
        self.monitor_thread.start()

        self.pad = inputs.devices.gamepads[0]
    
        self.can_pub = self.create_publisher(Frame, '/sent_messages', 10)
        self.cmd_publisher = self.create_publisher(Joy, '/gamepad_cmd', 10)
        self.msg_unittomux = Rcunittoomux()

        #beemobs pubs
        self.steering_pub = self.create_publisher(Autonomoussteeringmotcontrol, '/beemobs/AUTONOMOUS_SteeringMot_Control', 10)
        self.unittomux_pub = self.create_publisher(Rcunittoomux, '/beemobs/rc_unittoOmux', 10)
        self.thrt_pub = self.create_publisher(Rcthrtdata, '/beemobs/RC_THRT_DATA', 10)
        self.brake_pub = self.create_publisher(Autonomousbrakepedalcontrol, '/beemobs/AUTONOMOUS_BrakePedalControl', 10)
        self.hb_pub = self.create_publisher(Autonomoushbmotorcontrol, '/beemobs/AUTONOMOUS_HB_MotorControl', 10)

    def limit_gamepad_boom2_down(self, input): 
        if 0 == int(abs(round(((float(input) / float(255))) * self.joy_stick_standby_value ))):  
            return int(self.joy_stick_standby_value)
        else:
            return int(128 - (round(((float(input) / float(255))) * self.joy_stick_standby_value - 1 )))

    def limit_gamepad_boom2_up(self, input):
        if 0 == int(abs(round(((float(input) / float(255))) * self.joy_stick_standby_value ))):  
            return int(self.joy_stick_standby_value)
        else:
            return int(128 + (round(((float(input) / float(255))) * self.joy_stick_standby_value - 1 )))

    def limit_gamepad(self, input):
        if 120 < abs(round(((float(input) / float(self.game_pad_max_value)) + 1) * self.joy_stick_standby_value - 1 )) < 134:
            return int(self.joy_stick_standby_value)
        else:
            return int(abs(round(((float(input) / float(self.game_pad_max_value)) + 1) * self.joy_stick_standby_value - 1 )))

    def control_one_state(self): 
        if self.swing_angle != self.joy_stick_standby_value and self.arm_angle != self.joy_stick_standby_value:
            if abs(self.joy_stick_standby_value - self.swing_angle) > abs(self.joy_stick_standby_value - self.arm_angle):
                self.arm_angle = self.joy_stick_standby_value
            elif abs(self.joy_stick_standby_value - self.swing_angle) < abs(self.joy_stick_standby_value - self.arm_angle):
                self.swing_angle = self.joy_stick_standby_value
        if self.boom_angle != self.joy_stick_standby_value and self.bucket_angle != self.joy_stick_standby_value:
            if abs(self.joy_stick_standby_value - self.boom_angle) > abs(self.joy_stick_standby_value - self.bucket_angle):
                self.bucket_angle = self.joy_stick_standby_value
            elif abs(self.joy_stick_standby_value - self.boom_angle) < abs(self.joy_stick_standby_value - self.bucket_angle):
                self.boom_angle = self.joy_stick_standby_value

    def send_can_message(self, can_id, can_data):
        can_msg = Frame()
        can_msg.id = can_id
        can_msg.is_rtr = False
        can_msg.is_extended = True
        can_msg.is_error = False
        can_msg.dlc = 8
        can_msg.data = can_data

        self.can_pub.publish(can_msg)

    def monitor_gamepad(self):
        while True:
            try:
                events = inputs.get_gamepad()
                # 1. El frenini indir
                hb_msg = AUTONOMOUS_HB_MotorControl()
                hb_msg.AUTONOMOUS_HB_MotEN  = 1         # Motor aktif
                hb_msg.AUTONOMOUS_HB_MotState  = 1      # 1: İndir
                hb_msg.AUTONOMOUS_HB_Motor_PWM= 200    # PWM değeri (standart)
                self.hb_pub.publish(hb_msg)
                self.get_logger().info('El freni indiriliyor...')
                time.sleep(2)

                # 2. Aracı çalıştır ve ileri vitese al
                self.msg_unittomux = Rcunittoomux()
                self.msg_unittomux.rc_selectiongear = 1
                self.msg_unittomux.rc_ignition = 1
                self.unittomux_pub.publish(self.msg_unittomux)
                self.get_logger().info('Araç çalıştırıldı ve ileri vites seçildi.')
                time.sleep(1)

                # 3. Gaz ver
                thrt_msg = RCThrottleData()
                thrt_msg.rc_thrt_pedal_press = 0             # 0 = gaz aktif
                thrt_msg.rc_thrt_pedal_position = 150        # Hız seviyesi (100-250)
                self.throttle_pub.publish(thrt_msg)
                self.get_logger().info('Gaz veriliyor (150)')

                
            except Exception as e:
                self.get_logger().error(f'Exception in monitor_gamepad: {e}')
                continue

def main(args=None):
    rclpy.init(args=args)
    gamepad = Gamepad()
    gamepad.monitor_gamepad()
    # rclpy.spin(gamepad)
    # gamepad.destroy_node()
    # rclpy.shutdown()
    # time.sleep(0.05)

if __name__ == '__main__':
    main()
