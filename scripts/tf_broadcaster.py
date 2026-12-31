#!/usr/bin/env python3
"""Publish the pose of the turtle as a transform, and its velocity as odometry."""

from math import cos, sin

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from utils import every, ros_node, Turtle


def main():
    """Publish until the node is stopped."""
    with ros_node('tf_broadcaster') as node:
        name = node.declare_parameter('turtle_name', 'turtle1').value
        link = node.declare_parameter('link', 'base_link').value
        world_frame = node.declare_parameter('world_frame', 'map').value
        odom_frame = node.declare_parameter('odom_frame', 'odom').value

        broadcaster = TransformBroadcaster(node)
        odom_pub = node.create_publisher(Odometry, 'odom', 10)
        turtle = Turtle(node, name)

        transform = TransformStamped()
        transform.header.frame_id = world_frame
        transform.child_frame_id = link
        # The turtle knows exactly where it is, so odom and the world frame are the same place.
        odom = Odometry()
        odom.header.frame_id = odom_frame
        odom.child_frame_id = link

        for _ in every(0.01):
            (x,), (y,), (theta,) = turtle.get_pose()
            (v,), _, (w,) = turtle.get_velocity()
            stamp = node.get_clock().now().to_msg()

            transform.header.stamp = stamp
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = sin(theta / 2.0)
            transform.transform.rotation.w = cos(theta / 2.0)
            broadcaster.sendTransform(transform)

            odom.header.stamp = stamp
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation = transform.transform.rotation
            odom.twist.twist.linear.x = v
            odom.twist.twist.angular.z = w
            odom_pub.publish(odom)


if __name__ == '__main__':
    main()
