#!/usr/bin/env python3
"""Bench only: wheel odometry as the car's pose (/vesc/odom -> /car_state/odom), so the Pitwall bridge
shows the car moving when the wheels spin on the stand. No localization is involved."""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    n = Node("odom_relay")
    pub = n.create_publisher(Odometry, "/car_state/odom", 10)
    n.create_subscription(Odometry, "/vesc/odom", lambda m: pub.publish(m), 10)
    rclpy.spin(n)


if __name__ == "__main__":
    main()
