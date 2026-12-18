# Kodora

**Robotics made simple.** From a fresh laptop to a simulated robot avoiding
obstacles in a few minutes, on Windows and Linux. Create, run and debug your
robot in the Kodora app; write its nodes in Python. No ROS install, no build
step, no workspace to source.

> **Status: pre-alpha** (version 0.5.0). What v0.5 planned works: build
> your robot from a library of real parts in a 3D view (cars, arms, any
> mechanism with its joints), check that the real one would work, list
> what to buy, and code it with `robot.lidar.closest()` or
> `robot.shoulder.angle = 45`; the simulator moves its wheels, servos and
> sensors. Also: the Windows installer, the app with its code editor and
> its node editor, Python nodes, ready-made nodes and the debugging tools.
> v0.6 has started: `ros: true` in robot.yaml bridges the robot's topics
> to ROS 2 through rmw_zenoh ([Talk to ROS 2](docs/ros2.md); not tried
> with a real ROS 2 yet). See the [roadmap](ROADMAP.md) and the
> [vision](VISION.md).

## Install

Kodora is not on PyPI yet and has no public release: its installer is
built automatically on GitHub, for every change.

### On Windows

**1. Download the installer.**

1. Open the [list of Kodora builds](https://github.com/maxoupixou58/kodora/actions/workflows/wheels.yml?query=branch%3Amain+is%3Asuccess).
   Sign in to GitHub: downloads need an account (it is free).
2. Click the first line of the list: the latest build.
3. At the bottom of its page, under **Artifacts**, click
   **installer-windows-x64**. Your browser downloads
   `installer-windows-x64.zip`.
4. In your **Downloads** folder, right-click `installer-windows-x64.zip`,
   then **Extract All…** and **Extract**. You get a folder with one file
   inside, `kodora-setup.exe`.

**2. Run it.** Double-click `kodora-setup.exe`.

- Windows may say *Windows protected your PC*: the installer is not signed
  yet. Click **More info**, then **Run anyway**.
- Click **Next**, **Install**, then **Finish**. It needs no administrator
  rights, but it needs Internet: it downloads Python (a minute or two).

At the end, the Kodora app opens. It is in the Start menu: type `Kodora`,
then Enter. In a terminal (opened after the installation), `kd` works too.

To update Kodora, download and run the new installer: your projects stay.
To uninstall it: **Settings › Apps › Installed apps › Kodora ›
Uninstall**.

**If something goes wrong**

- *The installer says that Kodora could not be installed*: check your
  Internet connection and run the installer again. Its message ends with the
  name of its full log.
- *You installed Kodora with uv before (`uv tool install`)*: remove that
  copy with `uv tool uninstall kodora` in PowerShell, so that `kd` in a
  terminal is the installed one.
- Anything else: run `kd doctor` in a terminal. It checks your setup and
  says how to fix what is wrong.

### On Linux, or without the installer

Install [uv](https://docs.astral.sh/uv/getting-started/installation/), then
download the artifact **wheels-linux-x86_64** (or **wheels-windows-x64**)
from the [list of Kodora builds](https://github.com/maxoupixou58/kodora/actions/workflows/wheels.yml?query=branch%3Amain+is%3Asuccess),
as in step 1 above:

```console
unzip ~/Downloads/wheels-linux-x86_64.zip -d ~/kodora-wheel
uv tool install --force ~/kodora-wheel/*.whl         # keep the .whl file:
uv tool update-shell                                 # projects install Kodora from it
kd app                                               # open Kodora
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
3. The robot, a car made of real parts, drives around and turns away from
   obstacles. The red lines are its lidar.

![The project window: the Projects, Start, Stop and Restart buttons at the top, and the simulated robot with its lidar rays in a room with boxes and cylinders](docs/images/first-robot.png)

- The arrow keys (or WASD, ZQSD) drive the robot: the keyboard takes over
  from the nodes while a key is pressed. Drag to move the view, scroll to
  zoom, double-click to see the whole world.
- **■ Stop** stops the robot, **▶ Start** starts it again.
- **◀ Projects** goes back to the home screen, where your projects are
  listed. Closing the app stops the robot.

### Change it

Click the **Code** tab: the files of the project, with `main.py` open, the
robot's behavior. Click `robot.yaml`, change `speed: 0.3` to
`speed: 0.5`, and save with **Ctrl+S**. The app notices the change:

![The project window with the banner "Files changed since the robot started: restart it to apply them" and its Restart button](docs/images/app-changed.png)

Click **↻ Restart**: the robot starts again with your change, faster
(**▶ Start** and **↻ Restart** save the files first).

- **Mistakes show when you save**: the line number turns red, a red mark
  shows where, and the message is below the code (click it to go to the
  line). Python files are checked by Python, `robot.yaml` and the worlds as
  the robot reads them.

  ![The Code tab: the files of the project on the left, nodes/avoid.py with a parenthesis left open at line 19, the line number in red, and the message "line 19, column 20: SyntaxError: '(' was never closed" below the code](docs/images/app-code.png)

- **A node crashed?** In the **Logs** tab, the lines of its traceback that
  point to your files are underlined: click one, the Code tab opens the file
  at that line.
- A project is a folder (here `Documents\Kodora\my_robot`): you can also
  edit its files with another editor, such as [VS Code](https://code.visualstudio.com/).
  The Code tab reads them again, and asks first if it has unsaved changes.

### Add a ready-made node

Kodora comes with ready-made nodes: avoid obstacles, follow a wall, go to a
point, patrol, wander, and a safety stop that stops the robot before it
hits something. In the **Graph** tab:

1. Press **Shift+A** (or right-click the background): the Add menu opens
   under the mouse. Type `safety` and press Enter: `safety_stop` appears.
2. Draw a wire from the `/cmd_vel` output of `main` (on the right of its
   card) to the `/cmd_vel/in` input of `safety_stop`: `main` now sends its
   commands through `safety_stop`.
3. Click **↻ Restart**.

![The Graph tab: the cards of the parts, main and safety_stop, wired by their topics, with each topic's rate and latest value, and the parameters of the nodes as fields](docs/images/tutorial-safety.png)

Drag a parameter's field to change it while the robot runs: the node takes
the new value at once, and it is saved in `robot.yaml`. Ctrl+Z undoes any
change made in the graph.

Then follow the **[tutorial](docs/tutorial.md)**, step by step: your own
nodes, parameters and services, what to do when nodes do not talk to each
other, the simulated robot and its ready-made nodes, and several computers.

### Prefer the terminal?

Everything the app does is also a command:

```console
kd new my_robot --template mobile-robot
cd my_robot
kd run
```

```text
kodora 0.5.0 · robot `my_robot` · 1 node(s) + simulator · router 127.0.0.1:53012
[sim ] world worlds/room.yaml (8 × 6 m), robot at (1.0, 1.0)
[sim ] base: top speed 0.33 m/s, turns at up to 3.7 rad/s
[sim ]   because 7.2 V from the battery `battery` less 1.8 V lost in the L298N dual motor driver (board) = 5.4 V on 6 V motors: 97 rpm × π × 0.065 m = 0.33 m/s
[sim ] lidar: Slamtec RPLIDAR A1 on /scan, 5.5 Hz, 1455 rays, 0.15 to 12 m
[view] opening the window (drive: arrows / WASD / ZQSD)
[main] started (main.py)
Press Ctrl+C to stop.
```

`kd run` opens the same window, with **■ Stop** and **↻ Restart**. See all
the [commands](#commands).

## What is in a project

A project is a `robot.yaml`, a few Python scripts (the nodes) and, for a
simulated robot, a world. The robot is made of real parts, each fixed on
another (the first one by default):

```yaml
# robot.yaml
name: my_robot
simulator:
  world: worlds/room.yaml   # or worlds/maze.yaml, a world drawn as an image
  noise: true               # false: perfect lidar and wheels
parts:
  # The first part is the reference: the others are fixed on it.
  base:        { part: chassis-2wd-acrylic }
  motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }
  motor_right: { part: jga25-370-encoder, at: motor_right, power: driver }
  wheel_left:  { part: wheel-65mm, on: motor_left }
  wheel_right: { part: wheel-65mm, on: motor_right }
  caster:      { part: ball-caster, at: caster }
  lidar:       { part: rplidar-a1, at: [0.055, 0, 0], port: pi.usb }
  pi:          { part: raspberry-pi-4b, at: [-0.05, 0.035, 0], power: regulator }
  driver:      { part: l298n, at: [-0.06, -0.045, 0], power: battery, port: pi.gpio }
  battery:     { part: holder-2x18650, at: [-0.035, 0, -0.003], turn: [180, 0, 0] }
  regulator:   { part: lm2596, at: [0.0, -0.055, -0.003], turn: [180, 0, 0], power: battery, voltage: 5.1 }
nodes:
  main:
    run: main.py
    params:
      speed: 0.3            # m/s
      safe_distance: 0.5    # m
```

A node runs your script (`run: main.py`) or a ready-made node
(`use: wall_follower`; `kd catalog` lists them). `topics:` renames a topic
of a node without touching its code (`cmd_vel: cmd_vel/in`): that is what a
wire drawn in the Graph tab writes.

`main.py` gets one handle per part, named as in `robot.yaml`:

```python
# main.py
from kodora import Robot

robot = Robot()
robot.param("speed", 0.3)          # set in robot.yaml, can change while it runs
robot.param("safe_distance", 0.5)

@robot.every(seconds=0.1)
def drive() -> None:
    if robot.lidar.closest(60) < robot.params["safe_distance"]:  # within 60°
        robot.base.drive(0.0, 1.0)              # turn left on the spot
    else:
        robot.base.drive(robot.params["speed"])  # go straight

robot.spin()
```

`robot.base.pose` is where the encoders say the robot is,
`robot.lidar.distance(90)` what the lidar sees on its left. The robot is a
node like the others: a node can also use topics directly, as ROS does
(`Node`, below). The parts that talk are nodes, named as in `robot.yaml`:

| Topic      | Message     | Node    | What it is                                                    |
|------------|-------------|---------|---------------------------------------------------------------|
| `cmd_vel`  | `Twist`     | `base`  | the speed to drive at: `Twist.drive(speed, turn)`             |
| `odom`     | `Odometry`  | `base`  | where the encoders say the robot is (it drifts, as for real)  |
| `scan`     | `LaserScan` | `lidar` | the lidar: about 5.5 turns per second, distances in m         |
| `sim/pose` | `Pose`      | -       | where the robot really is (only in the simulator)             |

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

- **Graph**: the nodes and the topics between them, in a space that zooms
  and moves like a node editor. The wires go around the nodes, as in a
  block diagram, so feedback loops stay readable. Drag a node's parameter
  to change it while the robot runs; select a node and press N to call its
  services (such as `/sim/reset`, which puts the robot back at its start).
  In a project, the keys of Blender's node editor change the robot:
  Shift+A adds a node under the mouse, dragging a pin to another wires
  them, X removes what is selected, H folds it, and Ctrl+Z undoes.
- **Topics**: the type and rate of each topic; click one to see its latest
  message, updated live.
- **Logs**: the output of every node, filtered by node, by text, or to show
  only the problems.
- **Robot**: the simulator, when there is one, seen from above or in 3D.
- **Build** (in a project): the robot made of parts in 3D, with the library
  of parts beside it by type (Sensors › Lidars, then the models). Drag a
  part onto any face of the robot to add it to robot.yaml: it is fixed on
  the part under the pointer, turned to its face. Click a part to see its
  card and change it; drag it to move it, X removes it, R turns it,
  Shift+D copies it, M adds its mirror image on the other side; Ctrl+Z
  undoes. A part can move on the part it is on (`joint:`, the eleven
  joints of kinematic diagrams: a hinge, a slide, a ball joint…): drag
  it, or its sliders on the card, to move its joint. `link:` closes a
  loop (a four-bar linkage, a crank and its slider): the other parts
  follow the one dragged, and the status bar shows the mechanism's
  mobility and degree of hyperstatism.

![The Graph tab: the cards of the parts and the main node, wired by their topics, with each topic's rate and latest value, and the parameters of main as fields](docs/images/debug-window.png)

The same from a terminal, in the project folder, while the robot runs
(started by the app or by `kd run`):

```console
> kd node list
NODE   PROGRAM                                PUBLISHES  LISTENS TO
base   drive: jga25-370-encoder + wheel-65mm  /odom      /cmd_vel
lidar  part: rplidar-a1                       /scan      -
main   main.py                                /cmd_vel   /scan
> kd topic echo odom                      # any message, decoded and readable
> kd topic hz scan                        # messages per second
> kd topic pub cmd_vel "{linear: {x: 0.2}}"   # the type comes from the nodes
> kd param set main.speed 0.5             # the robot speeds up, robot.yaml is unchanged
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
| `kd new <name> --template robot-arm` | Create an arm of three servos that sweeps |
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
| `kd catalog [<node>]` | The ready-made nodes, used in `robot.yaml` with `use:`; `--copy` puts one's code into the project |
| `kd parts [<part>]` | The real parts a robot is built from (boards, sensors, motors…), with their values and sources; `--search` finds one; `--check` says what would go wrong with the real robot; `--shopping-list` what to buy |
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
- Messages are encoded in CDR, the ROS 2 wire format. With `ros: true` in
  robot.yaml, `kd run` also bridges the robot's topics to ROS 2 through
  rmw_zenoh, ROS 2's Zenoh middleware: see [Talk to ROS 2](docs/ros2.md).

## Contributing

See [CLAUDE.md](CLAUDE.md) for the build and test commands and the working
rules (every feature comes with tests; CI runs on Windows and Linux).

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
