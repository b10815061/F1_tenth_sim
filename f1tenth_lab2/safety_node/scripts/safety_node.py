#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
# TODO: include needed ROS msg type headers and libraries
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped, AckermannDrive

from std_msgs.msg import Float32


class SafetyNode(Node):
    """
    The class that handles emergency braking.
    """
    def __init__(self):
        super().__init__('safety_node')
        """
        One publisher should publish to the /drive topic with a AckermannDriveStamped drive message.

        You should also subscribe to the /scan topic to get the LaserScan messages and
        the /ego_racecar/odom topic to get the current speed of the vehicle.

        The subscribers should use the provided odom_callback and scan_callback as callback methods

        NOTE that the x component of the linear velocity in odom is the speed
        """
        self.speed = 0.
        # TODO: create ROS subscribers and publishers.
        self.odom_subscription = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.odom_callback,
            10)
        self.scan_subscription = self.create_subscription(
            LaserScan,
            'scan',
            self.scan_callback,
            10)
        # prevent unused variable warning
        self.odom_subscription  
        self.scan_subscription

        ## pre-defined stuffs for saving computation in callbacks
        self.costheta_array = None
        self.publisher = self.create_publisher(AckermannDriveStamped,'drive',10)
        self.brake_msg = AckermannDriveStamped()
        self.brake_msg.drive.speed = 0.
        self.threshold = 1.0
        ## debug things
        self.ttc_pub = self.create_publisher(Float32, 'debug/min_ttc',10)
        self.speed_pub = self.create_publisher(Float32, 'debug/speed', 10)

    def odom_callback(self, odom_msg):
        # TODO: update current speed
        self.speed = odom_msg.twist.twist.linear.x

    def scan_callback(self, scan_msg):
        # TODO: calculate TTC
        # self.get_logger().info(f"{scan_msg=}")
        if self.costheta_array is None:
            # for angle in range(scan_msg.angle_min,scan_msg.angle_max,scan_msg.angle_increment):
            angles = np.linspace(scan_msg.angle_min,scan_msg.angle_max,len(scan_msg.ranges))
            self.costheta_array = np.cos(angles)
        if self.speed > 0:
            r = np.array(scan_msg.ranges)
            r = np.nan_to_num(r,nan=100,posinf=100,neginf=100)
            ## r_dot = -speed * cosine(theta)
            r_dot = -self.speed * self.costheta_array
            ## r / {-r_dot}+
            iTTC = np.where(-r_dot > 0, r / -r_dot, np.inf)
            min_ttc_val = np.min(iTTC)
            ## debug things
            plot_val = np.clip(min_ttc_val,a_min=0,a_max=10) ## even if speed is set to 0, the odom return a minuscale number which makes the float part blows up
            # self.get_logger().info(f'{plot_val=}')
            # self.get_logger().info(f'{self.speed=}')
            self.ttc_pub.publish(Float32(data=float(plot_val)))
            self.speed_pub.publish(Float32(data=float(self.speed)))

            ## emergency brakes
            if np.min(iTTC) < self.threshold:
                # TODO: publish command to brake
                self.brake_msg.header.stamp = self.get_clock().now().to_msg()
                self.publisher.publish(self.brake_msg)

def main(args=None):
    rclpy.init(args=args)
    safety_node = SafetyNode()
    rclpy.spin(safety_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    safety_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()