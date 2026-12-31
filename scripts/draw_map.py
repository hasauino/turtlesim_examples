#!/usr/bin/env python3
"""Draw the walls of the map in turtlesim, with one turtle for each row."""

from concurrent.futures import ThreadPoolExecutor
import math

from utils import draw, ros_node, Turtle, World


def main():
    """Draw the map, then prepare turtle1 for its task."""
    with ros_node('draw_map') as node:
        task = node.declare_parameter('task', 'none').value
        step = node.declare_parameter('step', 0.5).value

        world = World(node)
        no_turtles = math.ceil(world.window_height / step)
        height = world.window_height / no_turtles
        turtles = [world.spawn(f't{i}', 0.0, i * height) for i in range(no_turtles)]
        with ThreadPoolExecutor(no_turtles) as pool:
            jobs = [pool.submit(draw, turtle, i * height, (i + 1) * height, world, step)
                    for i, turtle in enumerate(turtles)]
        for job in jobs:
            job.result()  # Raises the error of the job, if it had one
        # One by one: turtlesim loses requests when too many arrive together.
        for turtle in turtles:
            world.kill(turtle.turtle_name)

        turtle1 = Turtle(node, 'turtle1')
        if task == 'none':
            turtle1.set_pen(1)
        elif task == 'cleaning':
            turtle1.set_pen(50, 'erase', 'on')
        elif task == 'treasure':
            turtle1.set_pen(1)
            turtle1.set_pose(9, 9)
            turtle1.set_pen(20, 'red', 'on')
            turtle1.set_pose(9.2, 9)
            turtle1.set_pen(1)
            turtle1.set_pose(1, 1)
        else:
            node.get_logger().error(f"Unknown task '{task}': use none, cleaning or treasure")


if __name__ == '__main__':
    main()
