#!/usr/bin/env python3
"""A laser scanner: measures the distance from the turtle to the walls of the map."""

from math import cos, inf, sin

from sensor_msgs.msg import LaserScan
from utils import every, OCCUPIED, ros_node, Turtle, World


def measure(world, x, y, angle, range_min, range_max, increment):
    """Return the distance to the first wall in a direction, or infinity if there is none."""
    dx, dy = cos(angle), sin(angle)
    distance = range_min
    while distance <= range_max:
        if world.check(x + distance * dx, y + distance * dy) == OCCUPIED:
            return distance
        distance += increment
    return inf


def main():
    """Publish the scans."""
    with ros_node('fake_laser') as node:
        name = node.declare_parameter('turtle_name', 'turtle1').value
        map_topic = node.declare_parameter('map_topic', 'map').value
        range_max = node.declare_parameter('range_max', 3.0).value
        range_min = node.declare_parameter('range_min', 0.0).value
        angle_min = node.declare_parameter('angle_min', -1.5).value
        angle_max = node.declare_parameter('angle_max', 1.5).value
        frame_id = node.declare_parameter('frame_id', 'base_link').value
        linear_increment = node.declare_parameter('linear_increment', 0.1).value
        angle_increment = node.declare_parameter('angle_increment', 0.01).value
        frequency = node.declare_parameter('rate', 20.0).value

        pub = node.create_publisher(LaserScan, 'scan', 10)
        world = World(node, map_topic)
        turtle = Turtle(node, name)

        no_rays = round((angle_max - angle_min) / angle_increment) + 1
        msg = LaserScan()
        msg.header.frame_id = frame_id
        msg.angle_min = angle_min
        msg.angle_max = angle_min + (no_rays - 1) * angle_increment
        msg.angle_increment = angle_increment
        msg.range_min = range_min
        msg.range_max = range_max
        msg.scan_time = 1.0 / frequency

        for _ in every(1.0 / frequency):
            (x,), (y,), (heading,) = turtle.get_pose()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.ranges = [
                measure(world, x, y, heading + angle_min + i * angle_increment,
                        range_min, range_max, linear_increment)
                for i in range(no_rays)]
            pub.publish(msg)

            if world.check(x, y) == OCCUPIED:
                node.get_logger().warning('turtle crashed into wall', throttle_duration_sec=1.0)


if __name__ == '__main__':
    main()
