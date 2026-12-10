# Kodora

**Robotics made simple.** From a fresh laptop to a simulated robot avoiding
obstacles in a few minutes, on Windows and Linux. Write your nodes in Python;
no ROS install, no build step, no workspace to source.

> **Status: pre-alpha (v0.2 in progress).** Python nodes, publish/subscribe
> and the 2D simulator with its window work. Debugging tools and ROS 2
> interoperability come next: see the [roadmap](ROADMAP.md) and the
> [vision](VISION.md).

## Quick start

You only need [uv](https://docs.astral.sh/uv/getting-started/installation/)
(`winget install --id astral-sh.uv -e` on Windows).

```console
uv tool install kodora      # once published on PyPI, see "Try it today" below
kd new my_robot --template mobile-robot
cd my_robot
kd run
```

```text
kodora 0.0.1 · robot `my_robot` · 1 node(s) + simulator · router 127.0.0.1:53012
[sim  ] world worlds/room.yaml (8 × 6 m), robot at (1.0, 1.0)
[view ] opening the window (drive: arrows / WASD / ZQSD)
[avoid] started (nodes/avoid.py)
Press Ctrl+C to stop.
```

A window opens: the robot drives around and turns away from obstacles.

![The simulator window: the robot, its path and its lidar rays in a room with boxes and cylinders](docs/images/first-robot.png)

### Try it today (before the first release)

Kodora is not on PyPI yet. Every commit on `main` builds ready-to-install
packages (wheels). With the [GitHub CLI](https://cli.github.com/), on Windows
(PowerShell):

```powershell
gh run download --repo maxoupixou58/kodora --name wheels-windows-x64 --dir $HOME\kodora-wheel
$wheel = (Get-ChildItem $HOME\kodora-wheel\*.whl).FullName
uv tool install $wheel
kd new my_robot --template mobile-robot --kodora-source $wheel
cd my_robot
kd run
```

On Linux, use `--name wheels-linux-x86_64` and `wheel=$(ls ~/kodora-wheel/*.whl)`.

If `uv tool install` says that the wheel *is compatible with Windows
(`win_amd64`), but you're on Windows (`win32`)*, the Python that uv found
first is a 32-bit one: download `--name wheels-windows-x86` instead. Once
Kodora is on PyPI, uv will pick the right package by itself.

## Your first robot

A project is a `robot.yaml`, a few Python scripts (the nodes) and, for a
simulated robot, a world:

```yaml
# robot.yaml
name: my_robot
simulator:
  world: worlds/room.yaml   # or worlds/maze.yaml, a world drawn as an image
  noise: true               # false: perfect lidar and wheels
nodes:
  avoid:
    run: nodes/avoid.py
    params:
      speed: 0.3            # m/s
      safe_distance: 0.5    # m
```

The example node reads the lidar and drives the robot:

```python
# nodes/avoid.py
from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("avoid")
cmd = node.publisher("cmd_vel", Twist)
speed = node.params.get("speed", 0.3)
safe_distance = node.params.get("safe_distance", 0.5)

@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    front = min(scan.ranges_between(-0.5, 0.5))  # in front, ±30° (radians)
    if front < safe_distance:
        cmd.publish(Twist.drive(0.0, 1.0))       # turn left on the spot
    else:
        cmd.publish(Twist.drive(speed, 0.0))     # go straight

node.spin()
```

The simulated robot uses the usual ROS topic names:

| Topic      | Message     | What it is                                                       |
|------------|-------------|------------------------------------------------------------------|
| `cmd_vel`  | `Twist`     | publish to drive: `Twist.drive(speed, turn)` in m/s and rad/s     |
| `scan`     | `LaserScan` | the lidar, 10 times per second: 180 distances all around, in m    |
| `odom`     | `Odometry`  | where the wheels say the robot is (it drifts, as on a real robot) |
| `sim/pose` | `Pose`      | where the robot really is (only in the simulator)                 |

In the window, the arrow keys (or WASD, ZQSD) drive the robot: the keyboard
takes over from the nodes while a key is pressed. Drag to move the view,
scroll to zoom, double-click to see the whole world. Closing the window stops
everything. The robot stops by itself if it receives no command for half a
second, as a real robot should.

A world is a YAML file, in meters and radians:

```yaml
size: [8, 6]                # walls all around
start: [1.0, 1.0, 0.6]      # x, y, yaw of the robot
boxes:     [{ center: [3.5, 2.5], size: [1.2, 0.6], angle: 0.5 }]
cylinders: [{ center: [5.0, 3.8], radius: 0.4 }]
walls:     [[[2.8, 6.0], [2.8, 4.8]]]
image: maze.png             # optional: a map drawn as an image, dark = obstacle
resolution: 0.05            # meters per pixel of the image
```

## Nodes and messages

`kd new my_robot` (without `--template`) creates two nodes that exchange
messages of their own:

```yaml
# robot.yaml
name: my_robot
nodes:
  talker:
    run: nodes/talker.py
    params:
      rate_hz: 2
  listener:
    run: nodes/listener.py
```

Messages are plain Python classes, defined once and shared by every node:

```python
# nodes/messages.py
from kodora import msg

@msg
class Chatter:
    text: str
    count: int
```

```python
# nodes/talker.py
from messages import Chatter
from kodora import Node

node = Node("talker")
pub = node.publisher("chatter", Chatter)

@node.every(seconds=1 / node.params.get("rate_hz", 1))
def tick() -> None:
    pub.publish(Chatter(text="hello", count=1))

node.spin()
```

```python
# nodes/listener.py
from messages import Chatter
from kodora import Node

node = Node("listener")

@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    print(f"received {message}")

node.spin()
```

Message fields can be `bool`, `int`, `float`, `str`, `bytes`, `list[...]`,
other `@msg` classes, or sized numbers such as `kodora.i32` and `kodora.f32`.

## Commands

| Command | What it does |
|---|---|
| `kd new <name>` | Create a project with two example nodes |
| `kd new <name> --template mobile-robot` | Create a simulated robot that avoids obstacles |
| `kd run` | Start the simulator, its window and every node of `robot.yaml` (Ctrl+C to stop) |
| `kd run --headless` | The same, without the window (Raspberry Pi, server) |
| `kd doctor` | Check your setup and explain how to fix problems |

`kd` is a short alias of `kodora`.

## Clear errors

Every error has a code and says how to fix it. For example, if two nodes use
different definitions of a message on the same topic:

```text
error[KD0401] in node `listener`: type mismatch on topic `/chatter`: node `talker`
publishes Chatter(text: str, count: int), but this subscriber expects Chatter(text: str).
Fix: use the same message definition on both sides (same name, same fields in the
same order, same types).
```

## How it works

- The core, the CLI, the simulator and its window are written in **Rust**;
  you write **Python**.
- The simulator runs inside `kd run` (kinematics at 50 Hz, real time) and
  talks through the same topics as your nodes. On a real robot (planned),
  drivers will publish the same topics, so your nodes will not change.
- The window is a separate process: a graphics problem never stops the
  robot.
- Nodes talk through [Zenoh](https://zenoh.io). `kd run` starts a router that
  only listens on `127.0.0.1`: nothing is exposed to your network and no
  firewall prompt appears.
- Messages are encoded in CDR, the ROS 2 wire format, to prepare direct ROS 2
  interoperability.

## Contributing

See [CLAUDE.md](CLAUDE.md) for the build and test commands and the working
rules (every feature comes with tests; CI runs on Windows and Linux).

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
