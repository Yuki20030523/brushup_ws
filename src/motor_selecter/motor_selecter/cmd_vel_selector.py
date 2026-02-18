#!/usr/bin/env python3
from enum import auto
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import Joy

class CmdVelSelector(Node):
    def __init__(self):
        super().__init__('cmd_vel_selector')
        
        self.declare_parameter('auto_mode_button', 3)  
        self.auto_mode_button_ = self.get_parameter('auto_mode_button').value
        
        self.cmd_vel_pub_ = self.create_publisher(TwistStamped, '/cmd_vel_joy', 10)
        
        self.joy_sub_ = self.create_subscription(
            Joy, '/joy', self.joy_callback, qos_profile_sensor_data)
        self.auto_sub_ = self.create_subscription(
            TwistStamped, '/cmd_vel_auto', self.auto_cmd_callback, qos_profile_sensor_data)
        self.teleop_sub_ = self.create_subscription(
            TwistStamped, '/cmd_vel_teleop', self.teleop_cmd_callback, qos_profile_sensor_data)
        
        self.is_auto_mode_ = False # 初期状態　True: 自律移動モード, False: テレオペモード
        self.last_button_state_ = 0

        self.get_logger().info(f"CmdVelSelector started. Final output topic: /cmd_vel_joy (Type: TwistStamped)")
        self.get_logger().info(f"Press button index {self.auto_mode_button_} to switch modes.")
        self.print_mode()

        init_msg = TwistStamped()
        init_msg.header.stamp = self.get_clock().now().to_msg()
        init_msg.header.frame_id = "base_link"
        init_msg.twist.linear.x = 0.0
        init_msg.twist.angular.z = 0.0
        self.cmd_vel_pub_.publish(init_msg)


    def joy_callback(self, msg):
        current_button_state = msg.buttons[self.auto_mode_button_]
        if current_button_state == 1 and self.last_button_state_ == 0:
            self.is_auto_mode_ = not self.is_auto_mode_
            self.print_mode()
            stop_msg = TwistStamped()
            stop_msg.header.stamp = self.get_clock().now().to_msg()
            stop_msg.header.frame_id = "base_link" 
            stop_msg.twist.linear.x = 0.0
            stop_msg.twist.angular.z = 0.0
            self.cmd_vel_pub_.publish(stop_msg)
        self.last_button_state_ = current_button_state

    def teleop_cmd_callback(self, msg):
        if not self.is_auto_mode_:
            self.cmd_vel_pub_.publish(msg)
            self.get_logger().info(f'teleop mode: {msg.twist.linear.x}, {msg.twist.angular.z}')

    def auto_cmd_callback(self, msg):
        if self.is_auto_mode_:
            self.cmd_vel_pub_.publish(msg)
            self.get_logger().info(f'auto mode: {msg.twist.linear.x}, {msg.twist.angular.z}')

    def print_mode(self):
        mode = "AUTO" if self.is_auto_mode_ else "TELEOP"
        self.get_logger().info(f'---> Switched to {mode} mode <---')

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelSelector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()