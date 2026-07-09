#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from rdk_rm_slam.msg import NavigationMsg

class CmdVel2Serial(Node):
    def __init__(self):
        super().__init__('cmd_vel2serial')

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.cmd_vel_callback,
            10)

        self.publisher_ = self.create_publisher(NavigationMsg, '/nav/control', 10)

    def cmd_vel_callback(self, msg):
        nav_msg = NavigationMsg()
        nav_msg.linear_velocity_x = msg.linear.x
        nav_msg.angular_velocity_z = msg.angular.z
        self.publisher_.publish(nav_msg)
        self.get_logger().info(f'vx: {nav_msg.linear_velocity_x:.2f}, wz: {nav_msg.angular_velocity_z:.2f}')

def main(args=None):
    rclpy.init(args=args)
    cmd_vel2serial = CmdVel2Serial()
    rclpy.spin(cmd_vel2serial)
    cmd_vel2serial.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
