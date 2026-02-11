#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import numpy as np
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
import time




class WallFollow(Node):
    """ 
    Implement Wall Following on the car
    """
    def __init__(self):
        super().__init__('wall_follow_node')

        lidarscan_topic = '/scan'
        drive_topic = '/drive'

        # TODO: create subscribers and publishers
        self.scan_subscriber = self.create_subscription(LaserScan,lidarscan_topic,self.scan_callback,10)
        self.publisher = self.create_publisher(AckermannDriveStamped,drive_topic,10)

        # TODO: set PID gains
        self.kp = 30
        self.kd = 0.4
        # self.ki = 
        self.desired_distance = .6
        self.lookahead_distance = 1

        # TODO: store history
        # self.integral = 
        self.prev_error = 0
        # self.error = 

        # TODO: store any necessary values you think you'll need
        self.PERPENDICULAR = np.deg2rad(90)
        self.FRONT_LEFT = np.deg2rad(65)
        # self.angle_max = None
        self.angle_min = None
        self.angle = 0
        # self.laser_len = None
        self.angle_increment = None
        self.last_log_time = time.time()

    def get_range(self, range_data, angle):
        """
        Simple helper to return the corresponding range measurement at a given angle. Make sure you take care of NaNs and infs.

        Args:
            range_data: single range array from the LiDAR
            angle: between angle_min and angle_max of the LiDAR

        Returns:
            range: range measurement in meters at the given angle

        """

        #TODO: implement
        angle_index = round((angle - self.angle_min)/ self.angle_increment)
        return range_data[angle_index] 

    def get_error(self, range_data, dist):
        """
        Calculates the error to the wall. Follow the wall to the left (going counter clockwise in the Levine loop). You potentially will need to use get_range()

        Args:
            range_data: single range array from the LiDAR
            dist: desired distance to the wall

        Returns:
            error: calculated error
        """

        #TODO:implement
        range_data = np.array(range_data)
        range_data = np.nan_to_num(range_data,nan=100,posinf=100,neginf=100)
        ## refer to b and a in the illustration
        b = self.get_range(range_data,self.PERPENDICULAR)
        a = self.get_range(range_data,self.FRONT_LEFT)
        theta = np.abs(self.PERPENDICULAR - (self.FRONT_LEFT))
        alpha = np.arctan2((a * np.cos(theta) - b) , (a * np.sin(theta)))
        AB = b * np.cos(alpha)
        CD = AB + self.lookahead_distance * np.sin(alpha)
        self.cur_time = time.time()
        if self.cur_time - self.last_log_time > .5:
            print(f"\rB-Ray: {b:.2f} | A-Ray: {a:.2f} | theta: {theta:.2f} | Alpha: {alpha:.2f} | CD: {CD:.2f} | angle: {self.angle:.2f}", end='', flush=True)
            self.last_log_time = self.cur_time
        return 1 * (CD - self.desired_distance)

    def pid_control(self, error, velocity= 0):
        """
        Based on the calculated error, publish vehicle control

        Args:
            error: calculated error
            velocity: desired velocity

        Returns:
            None
        """
        # TODO: Use kp, ki & kd to implement a PID controller
        angle = self.kp * error + self.kd * (error - self.prev_error)
        self.prev_error = error
        # TODO: fill in drive message and publish
        abs_angle = np.abs(angle)
        speed = .5
        if abs_angle < 10:
            speed = 1.5
        elif abs_angle < 20:
            speed = 1.0
        drive_msg = AckermannDriveStamped()
        drive_msg.drive.speed = speed
        drive_msg.drive.steering_angle = np.deg2rad(angle)
        self.angle = angle
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(drive_msg)

    def scan_callback(self, msg):
        """
        Callback function for LaserScan messages. Calculate the error and publish the drive message in this function.

        Args:
            msg: Incoming LaserScan message

        Returns:
            None
        """
        if self.angle_increment is None:
            self.angle_min = msg.angle_min
            self.angle_increment = msg.angle_increment
        error = self.get_error(msg.ranges,self.desired_distance) # TODO: replace with error calculated by get_error()
        ## Do this after we know the angle
        #velocity = 0. # TODO: calculate desired car velocity based on error
        self.pid_control(error) # TODO: actuate the car with PID


def main(args=None):
    rclpy.init(args=args)
    print("WallFollow Initialized")
    wall_follow_node = WallFollow()
    rclpy.spin(wall_follow_node)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    wall_follow_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()