# {{name}}

A robot to build from nothing with [Kodora](https://github.com/maxoupixou58/kodora).

Open it in the Kodora app and go to the **Build** tab. Drop a first part from
the library: a chassis kit, or a plate of the Shapes. It is the reference: the
other parts are fixed on it, or on parts fixed on it. Motors take wheels,
servos take arms. Click a part to see its card, drag it to move it.

Then click **Start**. Until your robot has parts, a round robot stands in for
it: the arrow keys (or WASD, ZQSD) drive it.

To code it, add `main.py` and list it under `nodes:` in `robot.yaml`:

```yaml
nodes:
  main:
    run: main.py
```

```python
from kodora import Robot

robot = Robot()  # robot.<name of a part>: robot.lidar, robot.base...


@robot.every(seconds=0.1)
def drive() -> None:
    robot.base.drive(0.2)  # m/s


robot.spin()
```

- `robot.yaml`: the simulator (world, noise), the parts and the nodes.
- `worlds/room.yaml`: the world (size, start, boxes, cylinders, walls).
