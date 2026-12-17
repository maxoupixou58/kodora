# {{name}}

A simulated car made of real parts with [Kodora](https://github.com/maxoupixou58/kodora):
a 2WD acrylic chassis, two gear motors with encoders, a motor driver, two
18650 batteries, a 5 V regulator, a Raspberry Pi 4 and an RPLIDAR A1.

Open it in the Kodora app and click **Start**. After a change to a file,
click **Restart**. The **Build** tab shows its parts in 3D: click one to see
its card, drag one to move it, drop new ones from the library. Or, in a
terminal, in this folder:

```console
kd run              # the simulator, its window and the nodes (Ctrl+C or close the window to stop)
kd run --headless   # the same, without the window
kd doctor           # check that everything is set up correctly
```

In the window, the arrow keys (or WASD, ZQSD) drive the robot: the keyboard
takes over from the code while a key is pressed. Drag to move the view,
scroll to zoom, double-click to see the whole world.

## The code

`main.py` gets one handle per part of `robot.yaml`:

| Code                          | What it does                                                    |
|-------------------------------|-----------------------------------------------------------------|
| `robot.base.drive(0.3, 0.5)`  | drive at 0.3 m/s while turning left at 0.5 rad/s                |
| `robot.base.stop()`           | stop                                                            |
| `robot.base.pose`             | where the wheels say the robot is: `.x`, `.y` (m), `.yaw` (rad) |
| `robot.base.max_speed`        | its top speed, from its battery, motors and wheels (m/s)        |
| `robot.lidar.closest(60)`     | the closest thing in front of the lidar, within 60 degrees (m)  |
| `robot.lidar.distance(90)`    | what the lidar sees on its left (m)                             |
| `robot.lidar.scan`            | its latest turn: `LaserScan` (`ranges`, `angle(i)`)             |

The robot is a node: `robot.every`, `robot.param`, `robot.subscribe`
work as on any node.

While it runs, look at it and change it from a terminal, in this folder:

```console
kd node list                     # the nodes: main, and the parts that talk (base, lidar)
kd topic echo scan               # the messages of a topic
kd param set main.speed 0.5      # faster, without restarting
kd service call sim/reset        # put the robot back at the start
```

- `robot.yaml`: the simulator (world, noise), the parts, and the nodes.
- `main.py`: goes straight and turns away from obstacles. Make it better!
- `worlds/room.yaml`: the world (size, start, boxes, cylinders, walls).
- `worlds/maze.yaml` and `worlds/maze.png`: a world drawn as an image.

## Topics of the parts

| Topic      | Message     | Part    | What it is                                                     |
|------------|-------------|---------|----------------------------------------------------------------|
| `cmd_vel`  | `Twist`     | `base`  | the speed to drive at: `Twist.drive(speed, turn)`              |
| `odom`     | `Odometry`  | `base`  | where the encoders say the robot is (it drifts, as for real)   |
| `scan`     | `LaserScan` | `lidar` | the lidar, about 5 turns per second, distances all around (m)  |
| `sim/pose` | `Pose`      | -       | where the robot really is (only in the simulator)              |

The robot stops if it receives no command for half a second, as a real robot
should.
