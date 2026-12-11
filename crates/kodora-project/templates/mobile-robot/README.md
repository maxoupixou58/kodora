# {{name}}

A simulated mobile robot made with [Kodora](https://github.com/maxoupixou58/kodora).

Open it in the Kodora app and click **▶ Start**. After a change to a file,
click **↻ Restart**. Or, in a terminal, in this folder:

```console
kd run              # the simulator, its window and the nodes (Ctrl+C or close the window to stop)
kd run --headless   # the same, without the window
kd doctor           # check that everything is set up correctly
```

In the window, the arrow keys (or WASD, ZQSD) drive the robot: the keyboard
takes over from the nodes while a key is pressed. Drag to move the view,
scroll to zoom, double-click to see the whole world.

While it runs, look at it and change it from a terminal, in this folder:

```console
kd node list                     # the nodes, what they publish and listen to
kd topic echo scan               # the messages of a topic
kd param set avoid.speed 0.5     # faster, without restarting
kd service call sim/reset        # put the robot back at the start
```

- `robot.yaml`: the simulator (world, noise) and the nodes to start.
- `nodes/avoid.py`: goes straight and turns away from obstacles. Make it better!
- `worlds/room.yaml`: the world (size, start, boxes, cylinders, walls).
- `worlds/maze.yaml` and `worlds/maze.png`: a world drawn as an image.

## Topics of the simulated robot

| Topic      | Message     | What it is                                                        |
|------------|-------------|-------------------------------------------------------------------|
| `cmd_vel`  | `Twist`     | publish to drive: `Twist.drive(speed, turn)` in m/s and rad/s      |
| `scan`     | `LaserScan` | the lidar, 10 times per second: 180 distances all around, in m     |
| `odom`     | `Odometry`  | where the wheels say the robot is (it drifts, as on a real robot)  |
| `sim/pose` | `Pose`      | where the robot really is (only in the simulator)                  |

Messages are in `kodora.msgs`. The robot stops if it receives no command for
half a second, as a real robot should.
