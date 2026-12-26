#!/usr/bin/env python3

import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class WallFollower(Node):
    def __init__(self):
        super().__init__("wall_follower")

        self.first_scan_received = False
        self.hit = None

        self.previous_position = None
        self.traveled_distance = 0.0

        self.odom_subscription = self.create_subscription(
            Odometry,
            "/odom",
            self.odom_callback,
            10
        )

        self.sensor_log_timer = self.create_timer(
            1.0,
            self.log_sensor_values,
        )

        self.scan_subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data,
        )

        self.velocity_publisher = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.previous_position is None:
            self.previous_position = (x, y)
            return
        
        self.traveled_distance += math.hypot(
            x - self.previous_position[0], 
            y - self.previous_position[1]
        )

        self.previous_position = (x, y)

    def follow_right_wall(self):
        """Return a velocity command for following the wall on the right."""
        command = Twist()

        if self.distance_right is None or self.hit is None:
            # Stop
            return command

        wall_infront = self.distance_front is not None

        hit_distance, hit_angle = self.hit

        target_angle = math.radians(-90)
        angle_tolerance_right_edge = math.radians(20)
        angle_tolerance = math.radians(10)

        # Speed settings before trials
        # straight_speed = 0.10
        # turn_speed = 0.08
        # turn_rate = 0.10

        straight_speed = 0.16
        turn_speed = 0.14
        turn_rate = 0.20

        target_distance = 0.80
        max_distance_tolerance = 0.20
        max_distance_tolerance_right_edge = 0.45
        min_distance_tolerance = 0.05
        distance_front_tolerance = 2.0

        if (
            hit_angle < target_angle - angle_tolerance_right_edge
            or hit_angle > target_angle + angle_tolerance
            or (
                wall_infront
                and self.distance_front < distance_front_tolerance
            )
            or hit_distance > target_distance + max_distance_tolerance_right_edge
            or hit_distance < target_distance - max_distance_tolerance
        ):
            # Stop
            pass
        elif hit_distance < target_distance - min_distance_tolerance:
            if hit_angle > target_angle - angle_tolerance / 2:
                # Turn left
                command.angular.z = turn_rate
            command.linear.x = turn_speed
        elif hit_distance > target_distance + min_distance_tolerance:
            if hit_angle < target_angle + angle_tolerance / 2:
                # Turn right
                command.angular.z = -turn_rate
            command.linear.x = turn_speed
        elif hit_angle > target_angle + angle_tolerance / 10:
            # Turn left.
            command.angular.z = turn_rate
            command.linear.x = turn_speed
        elif hit_angle < target_angle - angle_tolerance / 10:
            # Turn right.
            command.angular.z = -turn_rate
            command.linear.x = turn_speed
        else:
            command.linear.x = straight_speed

        return command

    def closest_hit(self, msg, min_deg, max_deg):
        """Return the nearest valid hit as (distance, angle in radians), 
        or None in the given degree range."""
        
        min_angle = math.radians(min_deg)
        max_angle = math.radians(max_deg)
        
        hit_distance = float('inf')
        hit_angle = None

        for i, distance in enumerate(msg.ranges):

            curr_angle = msg.angle_min + i * msg.angle_increment

            if (
                min_angle <= curr_angle <= max_angle
                and msg.range_min <= distance <= msg.range_max
                and distance < hit_distance
            ):
                hit_distance = distance
                hit_angle = curr_angle

        if hit_angle is None:
            return None

        return hit_distance, hit_angle

    def scan_callback(self, msg):
        """Process the scan and publish one velocity command."""
        if not self.first_scan_received:
            num_ranges = len(msg.ranges)
            self.get_logger().info(
                f"First scan received: {num_ranges} ranges"
            )
            self.first_scan_received = True

        # min_deg_front = -5.0
        # max_deg_front = 5.0
        # min_deg_right = -95.0
        # max_deg_right = -85.0

        self.hit = self.closest_hit(msg, -120.0, -60.0)

        front_hit = self.closest_hit(msg, -5.0, 5.0)
        self.distance_front = front_hit[0] if front_hit is not None else None

        right_hit = self.closest_hit(msg, -95.0, -85.0)
        self.distance_right = right_hit[0] if right_hit is not None else None

        # command = Twist()
        
        command = self.follow_right_wall()

        self.velocity_publisher.publish(command)

    def log_sensor_values(self):
        """Log the latest front and right distances."""
        if not self.first_scan_received:
            return

        front = self.distance_front
        right = self.distance_right
        front_text = "no hit" if front is None else f"{front:.2f} m"
        right_text = "no hit" if right is None else f"{right:.2f} m"
        
        self.get_logger().info(
            f"Front: {front_text}, right: {right_text}"
        )

        if self.hit is not None:
            distance, angle = self.hit
            self.get_logger().info(
                f"Hit distance: {distance:.2f} m, hit angle: {math.degrees(angle):.2f}°"
            )

        self.get_logger().info(
            f"Traveled distance: {self.traveled_distance:.2f} m"
        )


def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
