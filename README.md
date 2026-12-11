# Kodora

**Robotics made simple.** From a fresh laptop to a simulated robot avoiding
obstacles in a few minutes, on Windows and Linux. Create, run and debug your
robot in the Kodora app; write its nodes in Python. No ROS install, no build
step, no workspace to source.

> **Status: pre-alpha (v0.4 in progress).** The app, Python nodes,
> publish/subscribe, the 2D simulator and the debugging tools work. Coming
> in v0.4: a Windows installer, a code editor in the app and ready-made
> nodes. Then v0.5: build your robot from real parts in a 3D view. See the
> [roadmap](ROADMAP.md) and the [vision](VISION.md).

## Install

Kodora is not on PyPI yet, and its Windows installer is on its way. Until
then, installing takes four steps, once.

### On Windows

**1. Install uv**, the tool that installs Kodora and Python. Open
**PowerShell** (in the Start menu, type `PowerShell`, then Enter), paste
this line and press Enter:

```powershell
winget install --id astral-sh.uv -e
```

Then close PowerShell.

**2. Download Kodora.** Every change to Kodora is built automatically, on
GitHub:

1. Open the [list of Kodora builds](https://github.com/maxoupixou58/kodora/actions/workflows/wheels.yml?query=branch%3Amain+is%3Asuccess).
   Sign in to GitHub: downloads need an account (it is free).
2. Click the first line of the list: the latest build.
3. At the bottom of its page, under **Artifacts**, click
   **wheels-windows-x64**. Your browser downloads `wheels-windows-x64.zip`.
4. In your **Downloads** folder, right-click `wheels-windows-x64.zip`, then
   **Extract All…** and **Extract**. You get a folder `wheels-windows-x64`
   with one file inside, `kodora-0.0.1-cp311-abi3-win_amd64.whl`.

Keep this file where it is: until Kodora is on PyPI, your projects install
Kodora from it.

**3. Install Kodora.** Open PowerShell again, paste these two lines and press
Enter:

```powershell
uv tool install --force (Get-ChildItem $HOME\Downloads\wheels-windows-x64\*.whl).FullName
uv tool update-shell
```

uv says `Installed 3 executables: kd, kodora, kodora-app`. Close PowerShell.

(If you extracted the file somewhere else: type `uv tool install --force `,
drag the `.whl` file from the File Explorer into the PowerShell window, and
press Enter.)

**4. Open Kodora.** Open PowerShell and type:

```powershell
kodora-app
```

The Kodora app opens. Next time, only this step is needed. To update
Kodora, delete the old `wheels-windows-x64` folder and zip, then do steps 2
and 3 again.

**If something goes wrong**

- *`kodora-app` is not recognized*: close every PowerShell window and open a
  new one (step 3 changed where Windows looks for programs).
- *uv says the wheel is compatible with Windows (`win_amd64`), but you're on
  Windows (`win32`)*: the Python that uv found first is a 32-bit one.
  Download **wheels-windows-x86** at step 2 instead, and use
  `wheels-windows-x86` in the command of step 3.
- Anything else: run `kd doctor` in PowerShell. It checks your setup and
  says how to fix what is wrong.

### On Linux

```console
curl -LsSf https://astral.sh/uv/install.sh | sh     # 1. install uv
# 2. download wheels-linux-x86_64 as above, then:
unzip ~/Downloads/wheels-linux-x86_64.zip -d ~/kodora-wheel
uv tool install --force ~/kodora-wheel/*.whl         # 3. install Kodora
uv tool update-shell
kd app                                               # 4. open Kodora
```

If the window does not open, `kd app` says which graphics libraries to
install (on Ubuntu: `sudo apt install libxkbcommon-x11-0 libegl1`).

## Your first robot

The app opens on its home screen:

![The home screen of the Kodora app: a new project from a template (Mobile robot, Hello, Empty), its name and folder, and the Create the project button; on the right, Open a project and the recent projects](docs/images/app-home.png)

1. **Mobile robot** is selected, and the project is named `my_robot`, in
   your `Documents\Kodora` folder. Click **Create the project**.
2. The project opens. Click **▶ Start**. The first time, Kodora prepares the
   project (*preparing the Python environment…*): it can take a minute.
3. The robot drives around and turns away from obstacles. The red lines are
   its lidar.

![The project window: the Projects, Start, Stop and Restart buttons at the top, and the simulated robot with its lidar rays in a room with boxes and cylinders](docs/images/first-robot.png)

- The arrow keys (or WASD, ZQSD) drive the robot: the keyboard takes over
  from the nodes while a key is pressed. Drag to move the view, scroll to
  zoom, double-click to see the whole world.
- **■ Stop** stops the robot, **▶ Start** starts it again.
- **◀ Projects** goes back to the home screen, where your projects are
  listed. Closing the app stops the robot.

### Change it

A project is a folder: here `Documents\Kodora\my_robot`. Open its
`robot.yaml` with any text editor (Notepad, or [VS Code](https://code.visualstudio.com/)
for the Python files), change `speed: 0.3` to `speed: 0.5` and save. The app
notices the change:

![The project window with the banner "Files changed since the robot started: restart it to apply them" and its Restart button](docs/images/app-changed.png)

Click **↻ Restart**: the robot starts again with your change, faster. The
same goes for the nodes, in the `nodes` folder: the robot's behavior is in
`nodes/avoid.py`.

Then follow the **[tutorial](docs/tutorial.md)**, step by step: your own
nodes, parameters and services, what to do when nodes do not talk to each
other, the simulated robot, and several computers.

### Prefer the terminal?

Everything the app does is also a command:

```console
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

`kd run` opens the same window, with **■ Stop** and **↻ Restart**. See all
the [commands](#commands).

## What is in a project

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
node.param("speed", 0.3)          # set in robot.yaml, can change while it runs
node.param("safe_distance", 0.5)

@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    front = min(scan.ranges_between(-0.5, 0.5))  # in front, ±30° (radians)
    if front < node.params["safe_distance"]:
        cmd.publish(Twist.drive(0.0, 1.0))       # turn left on the spot
    else:
        cmd.publish(Twist.drive(node.params["speed"], 0.0))  # go straight

node.spin()
```

The simulated robot uses the usual ROS topic names:

| Topic      | Message     | What it is                                                       |
|------------|-------------|------------------------------------------------------------------|
| `cmd_vel`  | `Twist`     | publish to drive: `Twist.drive(speed, turn)` in m/s and rad/s     |
| `scan`     | `LaserScan` | the lidar, 10 times per second: 180 distances all around, in m    |
| `odom`     | `Odometry`  | where the wheels say the robot is (it drifts, as on a real robot) |
| `sim/pose` | `Pose`      | where the robot really is (only in the simulator)                 |

The robot stops by itself if it receives no command for half a second, as a
real robot should.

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

## Debugging

The project window (in the app, or opened by `kd run`) shows the whole
running system, in tabs, even without a simulator:

- **Graph**: the nodes and the topics they publish and listen to. Click a
  node to change its parameters while the robot runs, or to call its
  services (such as `/sim/reset`, which puts the robot back at its start).
- **Topics**: the type and rate of each topic; click one to see its latest
  message, updated live.
- **Logs**: the output of every node, filtered by node, by text, or to show
  only the problems.
- **Robot**: the simulator, when there is one.

![The Graph tab: the simulator and the avoid node with their topics, and the panel of the avoid node with its parameters](docs/images/debug-window.png)

The same from a terminal, in the project folder, while the robot runs
(started by the app or by `kd run`):

```console
> kd node list
NODE   PROGRAM         PUBLISHES              LISTENS TO                SERVICES
avoid  nodes/avoid.py  /cmd_vel               /scan                     -
sim    simulator       /scan /odom /sim/pose  /cmd_vel /cmd_vel/teleop  /sim/reset
> kd topic echo odom                      # any message, decoded and readable
> kd topic hz scan                        # messages per second
> kd topic pub cmd_vel "{linear: {x: 0.2}}"   # the type comes from the nodes
> kd param set avoid.speed 0.5            # the robot speeds up, robot.yaml is unchanged
> kd service call sim/reset
```

`kd run` also tells you when nodes do not talk to each other, for example
after a typo in a topic name:

```text
warning[KD1101]: node `avoid` listens to /scna, but nobody publishes it
  did you mean /scan? (published by `sim`)
```

`kd doctor`, while the robot runs, adds a report of its nodes, topics and
problems.

Nodes can offer services and react to parameter changes:

```python
@msg
class Number:
    value: float

@node.service("double")
def double(request: Number) -> Number:
    return Number(value=request.value * 2)

result = node.call("double", Number(value=21), returns=Number)  # from another node

@node.on_param("speed")
def speed_changed(value: float) -> None:
    print(f"new speed: {value}")
```

### Several computers

To look at a robot from another computer of the same network (a Raspberry Pi
and a PC, two PCs), start it with `kd run --network` (or `network: true` in
`robot.yaml`). Then, on the other computer:

```console
> kd robots
ROBOT  ADDRESS       VERSION       NODES                  COMPUTER
rover  192.168.1.20  kodora 0.3.0  1 node(s) + simulator  raspberrypi
> kd view --robot rover                   # the same window, from afar
> kd topic echo scan --robot rover        # --robot works with every command
```

Anyone on the network can then see and control the robot: use `--network` on
networks you trust. If `kd robots` finds nothing (some school Wi-Fi networks
block discovery), use the address that `kd run --network` prints:
`--robot 192.168.1.20`.

## Commands

| Command | What it does |
|---|---|
| `kd app` | Open the Kodora app: create, open and run projects without typing commands |
| `kd new <name>` | Create a project with two example nodes |
| `kd new <name> --template mobile-robot` | Create a simulated robot that avoids obstacles |
| `kd run` | Start the simulator, its window and every node of `robot.yaml` (Ctrl+C to stop) |
| `kd run --headless` | The same, without the window (Raspberry Pi, server) |
| `kd run --network` | Also make the robot visible from the other computers of the network |
| `kd restart` | Read `robot.yaml` again and restart the running robot (the window stays open) |
| `kd stop` | Stop the running robot |
| `kd doctor` | Check your setup and explain how to fix problems |
| `kd node list` | The running nodes, with what they publish and listen to |
| `kd topic list \| echo \| hz \| pub` | See, measure and send the messages of a topic |
| `kd service list \| call` | See and call the services |
| `kd param list \| get \| set` | See and change the parameters while the robot runs |
| `kd view` | Open the window of a running robot |
| `kd robots` | The robots of the local network (started with `--network`) |

Commands that look at a running robot use the one that runs in the current
project (started by the app or by `kd run`), or another one with
`--robot NAME` (or its address).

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
- The app starts and stops your robot with `kd run`, the same command as in
  a terminal.
- The simulator runs inside `kd run` (kinematics at 50 Hz, real time) and
  talks through the same topics as your nodes. On a real robot (planned),
  drivers will publish the same topics, so your nodes will not change.
- The window is a separate process: a graphics problem never stops the
  robot.
- Nodes talk through [Zenoh](https://zenoh.io). `kd run` starts a router that
  only listens on `127.0.0.1`: nothing is exposed to your network and no
  firewall prompt appears, unless you ask for `--network`.
- Every node describes itself (topics with their types, services,
  parameters): the commands and the window read these descriptions, so a
  robot on another computer is debugged like a local one.
- Messages are encoded in CDR, the ROS 2 wire format, to prepare direct ROS 2
  interoperability.

## Contributing

See [CLAUDE.md](CLAUDE.md) for the build and test commands and the working
rules (every feature comes with tests; CI runs on Windows and Linux).

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
