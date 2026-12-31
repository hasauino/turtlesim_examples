#!/usr/bin/env python3
"""A bumber: a second turtle that sweeps in front of the first one and looks for walls."""

from math import cos, sin

from turtlesim_examples.msg import Bumber
from utils import every, OCCUPIED, ros_node, Turtle, World


def main():
    """Publish the direction of the walls that the second turtle touches."""
    with ros_node('fake_bumber') as node:
        name = node.declare_parameter('turtle_name', 'turtle1').value
        radius = node.declare_parameter('radius', 1.0).value
        frequency = node.declare_parameter('rate', 20.0).value

        pub = node.create_publisher(Bumber, 'bumber', 10)
        world = World(node)
        turtle = Turtle(node, name)
        (x,), (y,), _ = turtle.get_pose()
        scanner = world.spawn('turtle_scanner', x + radius, y)
        scanner.set_pen(1)

        theta = 0.0
        diff = 0.5
        angle = None
        for _ in every(1.0 / frequency):
            # The color sensor needs a moment after a move, so read it before the next one.
            if angle is not None and scanner.sense_color() == [0, 0, 0]:
                pub.publish(Bumber(distance=radius, theta=angle))

            theta += diff
            if theta > 1.5:
                diff = -0.3
            if theta < -1.5:
                diff = 0.3

            (x,), (y,), (heading,) = turtle.get_pose()
            angle = theta + heading
            scanner.set_pose(x + radius * cos(angle), y + radius * sin(angle))

            if world.check(x, y) == OCCUPIED:
                node.get_logger().warning('turtle crashed into wall', throttle_duration_sec=1.0)


if __name__ == '__main__':
    main()
