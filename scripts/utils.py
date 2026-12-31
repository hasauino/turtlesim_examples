"""Classes to control the turtles and to read the map, shared by the nodes of this package."""

from contextlib import contextmanager
import math
import signal
from threading import Event, Thread
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Empty
from turtlesim_msgs.msg import Color, Pose
from turtlesim_msgs.srv import Kill, SetPen, Spawn, TeleportAbsolute

OCCUPIED = 100
SERVICE_TIMEOUT = 5.0

COLORS = {
    'black': (0, 0, 0),
    'red': (255, 0, 0),
    'green': (0, 255, 0),
    'blue': (0, 0, 255),
    'yellow': (255, 255, 0),
    'erase': (69, 86, 255),  # turtlesim's background
    'normal': (179, 184, 255),  # turtlesim's default pen
}


@contextmanager
def ros_node(name):
    """
    Create a node and run its callbacks in a background thread until the block ends.

    The block can therefore wait for messages and services. On Ctrl-C, rclpy.ok() becomes false and
    the functions here that wait raise ExternalShutdownException, which ends the block quietly.
    """
    signal.signal(signal.SIGINT, lambda *_: None)  # rclpy handles it: no KeyboardInterrupt
    rclpy.init()
    node = rclpy.create_node(name)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    thread = Thread(target=_spin, args=(executor,), daemon=True)
    thread.start()
    try:
        yield node
    except Exception:
        if rclpy.ok():  # Otherwise it only failed because of the shutdown
            raise
    finally:
        rclpy.try_shutdown()
        thread.join()


def _spin(executor):
    try:
        executor.spin()
    except Exception:
        if rclpy.ok():  # Otherwise it only failed because of the shutdown
            raise


def _wait_until(condition):
    while not condition():
        if not rclpy.ok():
            raise ExternalShutdownException()
        time.sleep(0.01)


def _create_client(node, service_type, name):
    client = node.create_client(service_type, name)
    _wait_until(client.service_is_ready)
    return client


def _call(client, request):
    done = Event()
    client.call_async(request).add_done_callback(lambda _: done.set())
    deadline = time.monotonic() + SERVICE_TIMEOUT
    while not done.wait(0.1):
        if not rclpy.ok():
            raise ExternalShutdownException()
        if time.monotonic() > deadline:
            raise TimeoutError(f'{client.srv_name} did not answer')


def every(period):
    """Yield once every period (seconds) until the node is stopped."""
    next_time = time.monotonic()
    while rclpy.ok():
        yield
        now = time.monotonic()
        next_time = max(next_time + period, now)
        time.sleep(next_time - now)


class Turtle:
    """Controls one turtle and reads its sensors."""

    def __init__(self, node, turtle_name='turtle1'):
        """Connect to a turtle that exists, or wait until it does."""
        self.turtle_name = turtle_name
        self.__pose = None
        self.__velocity = None
        self.__color = None

        self.__pub = node.create_publisher(Twist, turtle_name + '/cmd_vel', 10)
        node.create_subscription(Pose, turtle_name + '/pose', self.__pose_cb, 10)
        node.create_subscription(Color, turtle_name + '/color_sensor', self.__color_cb, 10)
        self.__set_pen = _create_client(node, SetPen, turtle_name + '/set_pen')
        self.__set_pose = _create_client(
            node, TeleportAbsolute, turtle_name + '/teleport_absolute')
        _wait_until(lambda: self.__pose is not None and self.__color is not None)

    def __pose_cb(self, msg):
        self.__pose = [[msg.x], [msg.y], [msg.theta]]
        self.__velocity = [[msg.linear_velocity], [0.0], [msg.angular_velocity]]

    def __color_cb(self, msg):
        self.__color = [msg.r, msg.g, msg.b]

    def get_pose(self):
        """Return the pose as a 3x1 list: x (m), y (m), theta (rad)."""
        return self.__pose

    def get_velocity(self):
        """Return the velocity as a 3x1 list: x (m/s), y (always zero), theta (rad/s)."""
        return self.__velocity

    def sense_color(self):
        """Return the color under the turtle as [r, g, b]."""
        return self.__color

    def set_velocity(self, v, w):
        """Send a linear (m/s) and an angular (rad/s) velocity to the turtle."""
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.__pub.publish(msg)

    def set_pen(self, width, color='normal', state='off'):
        """Set the pen's width (pixels), its color (a name in COLORS), and turn it on or off."""
        r, g, b = COLORS[color]
        request = SetPen.Request(r=r, g=g, b=b, width=width, off=int(state == 'off'))
        _call(self.__set_pen, request)

    def set_pose(self, x, y, theta=0.0):
        """Move the turtle at once. It draws a line on the way if its pen is on."""
        request = TeleportAbsolute.Request(x=float(x), y=float(y), theta=float(theta))
        _call(self.__set_pose, request)


class World:
    """The turtlesim window, with the map that belongs to it."""

    window_width = 11.08888912
    window_height = 11.08888912

    def __init__(self, node, map_topic='map'):
        """Wait for the map and for turtlesim."""
        self.__node = node
        self.__map = None
        # The map server publishes the map once, and keeps it for subscribers that come later.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, map_topic, self.__map_cb, qos)
        node.get_logger().info('Waiting for the map')
        _wait_until(lambda: self.__map is not None)
        node.get_logger().info('Received the map')

        self.__clear = _create_client(node, Empty, 'clear')
        self.__reset = _create_client(node, Empty, 'reset')
        self.__spawn = _create_client(node, Spawn, 'spawn')
        self.__kill = _create_client(node, Kill, 'kill')

    def __map_cb(self, msg):
        self.__map = msg

    def check(self, x, y):
        """Return the map's value at a point: 0 is free, 100 is a wall or outside the map."""
        info = self.__map.info
        column = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)
        if 0 <= column < info.width and 0 <= row < info.height:
            return self.__map.data[row * info.width + column]
        return OCCUPIED

    def clear(self):
        """Erase everything that the turtles drew."""
        _call(self.__clear, Empty.Request())

    def reset(self):
        """Go back to one turtle in an empty window."""
        _call(self.__reset, Empty.Request())

    def spawn(self, name, x, y, theta=0.0):
        """Add a turtle, or use the one that already has this name."""
        request = Spawn.Request(x=float(x), y=float(y), theta=float(theta), name=name)
        _call(self.__spawn, request)
        return Turtle(self.__node, name)

    def kill(self, turtle_name):
        """Remove a turtle."""
        _call(self.__kill, Kill.Request(name=turtle_name))


def draw(turtle, start, end, world, step):
    """Draw the walls between two heights with a turtle, row by row."""
    y = start
    while y <= end:
        turtle.set_pen(1)
        x = 0.0
        turtle.set_pose(x, y)
        while x <= world.window_width:
            state = 'on' if world.check(x, y) == OCCUPIED else 'off'
            turtle.set_pen(math.ceil(step * 50.0), color='black', state=state)
            turtle.set_pose(x, y)
            x += step
        y += step
