# turtlesim_examples

Examples that make turtlesim do navigation: draw a map, and give the turtle a fake laser scanner, a fake bumber and Nav2.

| Branch | ROS version |
|---|---|
| `main`, `lyrical` | ROS 2 Lyrical |
| `kinetic` | ROS 1 Kinetic |

## Install

Clone this branch into the `src` folder of a ROS 2 Lyrical workspace:

```sh
git clone -b lyrical https://github.com/hasauino/turtlesim_examples.git src/turtlesim_examples
```

Install the dependencies and build:

```sh
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select turtlesim_examples
source install/setup.bash
```

With [pixi](https://pixi.sh) and [RoboStack](https://robostack.github.io), use this instead of `rosdep`:

```sh
pixi add ros-lyrical-desktop ros-lyrical-navigation2
```

This version has only been tested on macOS (Apple Silicon) with RoboStack.

## Examples

To drive the turtle with the arrow keys in any of the examples, run this in another terminal:

```sh
ros2 run turtlesim turtle_teleop_key
```

### 1. Bumber

A second turtle sweeps in front of the first one and acts as a bumber. When it touches a wall, its direction is published on `/bumber`.

```sh
ros2 launch turtlesim_examples bumber.launch.py
```

![turtle with fake bumber](include/2.gif)

### 2. Laser scanner

The scans are on `/scan`, and RViz shows them.

```sh
ros2 launch turtlesim_examples laser.launch.py
```

![turtle with fake laser](include/0.gif)

### 3. Navigation

Start example 2. When the map is drawn, start Nav2 in another terminal:

```sh
ros2 launch turtlesim_examples navigation.launch.py
```

Click **2D Goal Pose** in RViz, then click and drag on the map to send the turtle there.

![turtle with navigation](include/1.gif)

### Only the map

```sh
ros2 launch turtlesim_examples draw.launch.py
```

## Launch arguments

For all the examples except `navigation.launch.py`:

| Argument | Default | Description |
|---|---|---|
| `map` | `map3` | `map1`, `map2` or `map3` |
| `task` | `treasure` | What turtle1 does: `treasure` puts a red treasure on the map, with `cleaning` the turtle erases where it drives, `none` does nothing |
| `use_rviz` | `true` | Start RViz (only `laser.launch.py`) |

## Troubleshooting

**`Could not load library libturtlesim_examples__...` on macOS:** the launch files avoid this, but other commands that use the `Bumber` message need the workspace to be sourced in the same terminal. `pixi run` is not enough. For example, to see the messages:

```sh
source install/setup.zsh
ros2 topic echo /bumber
```

To start the bumber without its launch file, also add a prefix:

```sh
ros2 run --prefix python3 turtlesim_examples fake_bumber.py
```

## License

MIT, see [LICENSE](LICENSE).
