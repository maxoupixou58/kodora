# Kodora tutorial

This tutorial goes from an empty folder to a simulated robot that you
understand, change and debug. It takes about an hour. You will:

1. create a project and run it, in the Kodora app;
2. look inside the running robot;
3. write your own node;
4. give it parameters that change while the robot runs;
5. give it services;
6. find out why nodes do not talk to each other;
7. drive a simulated mobile robot, add a ready-made node to it, and make it
   smarter;
8. look at a robot from another computer.

Every output below comes from a real run. Ports, counts, positions and
addresses will differ on your computer.

## Before you start

You only need **Kodora installed**: see [Install](../README.md#install).
Everything happens in the Kodora app, which has its own code editor.

A **terminal** is optional: the parts *From a terminal* show the commands
that do the same as the app, and more. To follow them, open a terminal in
the project folder: in the File Explorer, open the folder, right-click an
empty area, then **Open in Terminal** (on Windows 10: Shift + right-click,
**Open PowerShell window here**). The commands are the same in PowerShell
and in a Linux terminal.

## 1. Your first project

Open the Kodora app. On its home screen, choose **Hello**, name the project
`my_robot` and click **Create the project**. (If you already have a
`my_robot` from the README, choose another name: only the name changes in
the outputs below.)

The project opens. Click **▶ Start**. The first time, Kodora prepares the
project's Python environment: it takes a few seconds. Then open the
**Logs** tab:

![The Logs tab of the app: talker publishes Chatter messages, listener receives them](images/tutorial-logs.png)

Two programs run, the **nodes**. `talker` publishes a message twice per
second on the **topic** `chatter`; `listener` listens to that topic and
prints what it receives. Each line of output starts with the name of the
node that printed it.

To stop, click **■ Stop**: every node stops. Closing the app does too.

From a terminal, the same is `kd new my_robot`, `cd my_robot`, then
`kd run`. It prints the same lines, and opens the same window:

```text
kodora 0.0.1 · robot `my_robot` · 2 node(s) · router 127.0.0.1:43241
[view    ] opening the window
[talker  ] started (nodes/talker.py)
[listener] started (nodes/listener.py)
Press Ctrl+C to stop.
[talker  ] published Chatter(text='hello', count=1)
[listener] received  Chatter(text='hello', count=1)
[talker  ] published Chatter(text='hello', count=2)
[listener] received  Chatter(text='hello', count=2)
```

There, to stop, press Ctrl+C or close the window:

```text
Stopping…
[talker  ] stopped
[listener] stopped
```

### What is in the project

The project is a folder, in `Documents\Kodora`. Its files are in the
**Code** tab: click one to open it, change it, and press Ctrl+S to save it
(saving checks the syntax). You may also open the folder in another editor,
such as VS Code: the app sees the changes.

```text
my_robot/
├── robot.yaml          the nodes to start, and their parameters
├── pyproject.toml      the Python dependencies of the project (Kodora)
├── README.md
└── nodes/
    ├── messages.py     the messages that the nodes exchange
    ├── talker.py
    └── listener.py
```

`robot.yaml` lists the nodes that start with the robot:

```yaml
name: my_robot
nodes:
  talker:
    run: nodes/talker.py
    params:
      rate_hz: 2
  listener:
    run: nodes/listener.py
```

A **message** is a Python class marked with `@msg`. Its fields have types:

```python
# nodes/messages.py
from kodora import msg


@msg
class Chatter:
    text: str
    count: int
```

Define each message once, in `messages.py`, and import it in every node that
uses it: a publisher and a subscriber must use the same definition.

```python
# nodes/talker.py
from messages import Chatter

from kodora import Node

node = Node("talker")
pub = node.publisher("chatter", Chatter)
count = 0


@node.every(seconds=1 / node.params.get("rate_hz", 1))
def tick() -> None:
    global count
    count += 1
    message = Chatter(text="hello", count=count)
    pub.publish(message)
    print(f"published {message}")


node.spin()
```

- `Node("talker")` creates the node. Give it the same name as in
  `robot.yaml`.
- `node.publisher("chatter", Chatter)` sends `Chatter` messages on the topic
  `chatter`.
- `@node.every(seconds=...)` calls the function regularly. Here the period
  comes from the parameter `rate_hz` of `robot.yaml`.
- `node.spin()` runs the timers and the callbacks until the robot stops. It
  runs them one at a time: a callback that takes long delays the others.

```python
# nodes/listener.py
from messages import Chatter

from kodora import Node

node = Node("listener")


@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    print(f"received  {message}")


node.spin()
```

`@node.subscribe("chatter")` calls the function with each message of the
topic. The type of the messages comes from the annotation `message: Chatter`.

## 2. Look inside a running robot

Click **▶ Start** again.

### In the app

This project has no simulator, so the app shows the **Graph** tab:
`talker` → `listener`. Each node is a card: what it publishes on the right,
its parameters, what it listens to on the left, with the rate and the latest
value of each topic. A wire is a topic: wires go around the cards, and one
that comes back to an earlier node (a feedback loop) passes below them, with
the topic's name.

- **Graph**: the mouse wheel zooms, dragging the background moves the view,
  Home shows everything. Drag a node to move it; ▾ folds it. Drag a
  parameter's field to change it, or click it to type a value. Click a
  topic's name to see its messages; press N for the node's services. The
  [cheat sheet](#9-cheat-sheet) lists the keys.
- **Topics**: every topic with its type, rate, publishers and subscribers.
  Click one to see its latest message, updated live.
- **Logs**: the output of every node. Filter by node, by text, or tick
  *warnings and errors only*.

### From a terminal

Open a terminal in the project folder (see [Before you
start](#before-you-start)). The commands find the robot that runs in this
folder, started by the app or by `kd run`.

```console
> kd node list
NODE      PROGRAM            PUBLISHES  LISTENS TO
listener  nodes/listener.py  -          /chatter
talker    nodes/talker.py    /chatter   -
> kd topic list
TOPIC     TYPE     RATE    PUBLISHED BY  LISTENED TO BY
/chatter  Chatter  2.0 Hz  talker        listener
```

`kd topic echo` prints the messages of a topic as they arrive (Ctrl+C to
stop, or `--once` for one message):

```console
> kd topic echo chatter
--- /chatter (Chatter from talker)
text: "hello"
count: 9
--- /chatter (Chatter from talker)
text: "hello"
count: 10
```

`kd topic hz` measures the rate, and `kd param list` shows the parameters:

```console
> kd topic hz chatter
Measuring the rate of /chatter (Ctrl+C to stop)…
   2.0 Hz   gaps 500–500 ms   from talker
   2.0 Hz   gaps 500–500 ms   from talker
> kd param list
PARAMETER       VALUE
talker.rate_hz  2
```

If no robot runs in the folder, the commands say so:

```text
error[KD0709]: no robot is running in C:\Users\you\my_robot
  fix: start the robot with `kd run` in another terminal, then run this command again (for a robot of the network, add `--robot NAME`: `kd robots` lists them)
```

## 3. Write your own node

Let's add a node `shouter`: it listens to `chatter` and repeats each message
on the topic `shout`, in capitals.

In the **Graph** tab, put the mouse where the node should go and press
**Shift+A** (or right-click the background, or click **+ Node**): the Add
menu opens. Type `shouter`. No ready-made node has that name, so the menu
offers a **New Python node**:

![The Add menu of the Graph tab: the search "shouter" and the entry New Python node `shouter`](images/tutorial-add.png)

Press Enter. Kodora creates `nodes/shouter.py`, adds the node to
`robot.yaml`, and opens the new file in the Code tab. It holds a small node
that prints a line every second. Replace its code with:

```python
"""Listens to `chatter` and repeats it on `shout`, in capitals."""

from messages import Chatter

from kodora import Node

node = Node("shouter")
pub = node.publisher("shout", Chatter)


@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    pub.publish(Chatter(text=message.text.upper() + "!", count=message.count))


node.spin()
```

Press Ctrl+S to save it. `robot.yaml` now ends with the new node (without
the app, create the file in any editor and add these lines yourself):

```yaml
  shouter:
    run: nodes/shouter.py
```

The robot reads `robot.yaml` and the nodes when it starts: the app says
*Files changed since the robot started*. Click **↻ Restart** (in a
terminal, Ctrl+C then `kd run` again). The Graph tab now shows `shouter`,
wired to `talker` by `/chatter`, and publishing `/shout`. From a terminal:

```console
> kd node list
NODE      PROGRAM            PUBLISHES  LISTENS TO
listener  nodes/listener.py  -          /chatter
shouter   nodes/shouter.py   /shout     /chatter
talker    nodes/talker.py    /chatter   -
> kd topic list
TOPIC     TYPE     RATE    PUBLISHED BY  LISTENED TO BY
/chatter  Chatter  2.0 Hz  talker        listener shouter
/shout    Chatter  2.0 Hz  shouter       -
> kd topic echo shout --once
--- /shout (Chatter from shouter)
text: "HELLO!"
count: 9
```

Nobody listens to `/shout` yet, and that is fine: a node may publish for
whoever needs it later.

> **Try it**: write a node that listens to `shout` and prints its messages,
> or a new message in `messages.py` (for example the length of the text) and
> publish it.

## 4. Parameters

A **parameter** is a setting of a node, such as a speed or a threshold. It
is set in `robot.yaml` and can change while the robot runs, without
restarting it.

In `shouter.py`, declare a parameter after the publisher, and read it where
you use it:

```python
node.param("exclamations", 1)  # how many "!" to add


@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    text = message.text.upper() + "!" * node.params["exclamations"]
    pub.publish(Chatter(text=text, count=message.count))
```

`node.param(name, default)` declares the parameter; a value in `robot.yaml`
wins over the default. Give it one, in the Code tab:

```yaml
  shouter:
    run: nodes/shouter.py
    params:
      exclamations: 2
```

Save, then click **↻ Restart**. In the Graph tab, the card of `shouter` now
has a field `exclamations`, set to 2. Drag it to the right to raise it, or
click it, type `5` and press Enter: the node uses the new value at once,
and the window saves it in `robot.yaml`. Ctrl+Z puts the old value back, in
the node and in the file. A value that does not fit (`0.5`, or `many`) is
refused with the error shown below, and nothing is saved.

From a terminal, `kd param set` changes the parameter in the running node:

```console
> kd topic echo shout --once
--- /shout (Chatter from shouter)
text: "HELLO!!"
count: 6
> kd param set shouter.exclamations 5
shouter.exclamations: 2 → 5
(changed while the robot runs: robot.yaml is not modified)
> kd topic echo shout --once
--- /shout (Chatter from shouter)
text: "HELLO!!!!!"
count: 7
```

Unlike the window, `kd param set` does not modify `robot.yaml`: at the next
start, the node takes the value of `robot.yaml` again. Kodora checks the
value and the name:

```console
> kd param set shouter.exclamations 0.5
error[KD0907]: the parameter `exclamations` of node `shouter` is an integer (it is 5): it cannot be set to a number 0.5.
  fix: give a value of the same kind (an integer is accepted for a number).
> kd param set shouter.exclamation 3
error[KD0906]: node `shouter` has no parameter `exclamation`.
  fix: did you mean `exclamations`?
```

**Read `node.params[...]` where you use the value**, not once at the start:
otherwise a change while the robot runs has no effect. That is the case of
`rate_hz` in `talker.py`: it is read once, to set the period of the timer,
so changing it takes effect at the next restart only.

To react when a parameter changes, add a callback:

```python
@node.on_param("exclamations")
def exclamations_changed(value: int) -> None:
    print(f"now shouting with {value} exclamation mark(s)")
```

```text
[shouter ] parameter `exclamations` changed to 5
[shouter ] now shouting with 5 exclamation mark(s)
```

## 5. Services

A topic is a stream of messages. A **service** is a question with an
answer, asked when needed: reset the simulation, mute a node, compute
something.

Add a service to `shouter.py` that mutes the node, or unmutes it when it is
already muted:

```python
muted = False


@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    if muted:
        return
    text = message.text.upper() + "!" * node.params["exclamations"]
    pub.publish(Chatter(text=text, count=message.count))


@node.service("shouter/mute")
def mute() -> None:
    global muted
    muted = not muted
    print("muted" if muted else "shouting again")
```

A service function without parameter takes no request; without return type
(or `-> None`), it answers nothing. Restart the robot, then:

```console
> kd service list
SERVICE        REQUEST  ANSWER  NODE
/shouter/mute  Empty    Empty   shouter
> kd service call shouter/mute
Called /shouter/mute: done (`shouter` answered Empty).
```

```text
[shouter ] muted
```

`kd topic echo shout` now prints nothing, until the next call. In the
window, a service without request gets a button in the node's panel (select
the node, then press N):

![The Graph tab of the tutorial project: the cards of talker, listener and shouter wired by their topics, and the side panel of shouter with its services](images/tutorial-panel.png)

### A service with a request and an answer

The types of the request and of the answer come from the annotations:

```python
@node.service("shouter/shout")
def shout_once(request: Chatter) -> Chatter:
    return Chatter(text=request.text.upper() + "!", count=request.count)
```

From the terminal, write the request in YAML; missing fields are 0 (or
empty):

```console
> kd service call shouter/shout "{text: hi}"
Answer of /shouter/shout (Chatter from `shouter`):
text: "HI!"
count: 0
```

From another node, use `node.call`. For example, a node `asker` (add it like
`shouter`: Shift+A in the Graph tab, `asker`, Enter), whose
`nodes/asker.py` is:

```python
from messages import Chatter

from kodora import Node

node = Node("asker")


@node.every(seconds=3)
def ask() -> None:
    answer = node.call("shouter/shout", Chatter(text="are you there?", count=1), returns=Chatter)
    print(f"shouter answered {answer.text}")


node.spin()
```

```text
[asker   ] shouter answered ARE YOU THERE?!
```

`node.call` waits up to 2 seconds (change it with `timeout=`). It raises
`ServiceError` when nobody offers the service, when the types differ or when
the service fails, and `ServiceTimeoutError` when the answer does not come in
time. If a service function raises an exception, the caller gets the error
and the node that offers the service keeps running.

A misspelled service name is caught too:

```console
> kd service call shouter/shot
error[KD0901]: no node offers the service `/shouter/shot`.
  fix: did you mean `/shouter/shout`? (offered by `shouter`)
```

<details>
<summary>The whole <code>nodes/shouter.py</code> at this point</summary>

```python
"""Listens to `chatter` and repeats it on `shout`, in capitals."""

from messages import Chatter

from kodora import Node

node = Node("shouter")
pub = node.publisher("shout", Chatter)
node.param("exclamations", 1)  # how many "!" to add
muted = False


@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    if muted:
        return
    text = message.text.upper() + "!" * node.params["exclamations"]
    pub.publish(Chatter(text=text, count=message.count))


@node.on_param("exclamations")
def exclamations_changed(value: int) -> None:
    print(f"now shouting with {value} exclamation mark(s)")


@node.service("shouter/mute")
def mute() -> None:
    global muted
    muted = not muted
    print("muted" if muted else "shouting again")


@node.service("shouter/shout")
def shout_once(request: Chatter) -> Chatter:
    return Chatter(text=request.text.upper() + "!", count=request.count)


node.spin()
```

</details>

## 6. When nodes do not talk to each other

Three common mistakes, and what Kodora tells you. Make each one, look, then
undo it.

### A typo in a topic name

In `shouter.py`, write `@node.subscribe("chater")` instead of `"chatter"`.
A few seconds after the start, a warning appears in the Logs tab (and in
the output of `kd run`, in a terminal):

```text
warning[KD1101]: node `shouter` listens to /chater, but nobody publishes it
  did you mean /chatter? (published by `talker`)
```

The Graph tab shows the same warning, and outlines the nodes involved:

![The Graph tab with the warning KD1101: shouter listens to /chater, which nobody publishes](images/tutorial-warning.png)

`kd doctor`, run while the robot runs, adds a report of the running system
after its usual checks:

```console
> kd doctor
…
The robot `my_robot` is running (router 127.0.0.1:43755):
  NODE      PROGRAM            PUBLISHES  LISTENS TO  SERVICES
  listener  nodes/listener.py  -          /chatter    -
  shouter   nodes/shouter.py   /shout     /chater     /shouter/mute
  talker    nodes/talker.py    /chatter   -           -
  TOPIC     TYPE     RATE    PUBLISHED BY  LISTENED TO BY
  /chater   Chatter  -       -             shouter
  /chatter  Chatter  2.0 Hz  talker        listener
  /shout    Chatter  -       shouter       -
  ! [KD1101] node `shouter` listens to /chater, but nobody publishes it
      fix: did you mean /chatter? (published by `talker`)
The robot runs, but its nodes may not talk to each other: see the `fix:` lines above.
```

### Two different definitions of a message

In `listener.py`, replace `from messages import Chatter` with a definition
of its own that has forgotten a field:

```python
from kodora import Node, msg


@msg
class Chatter:
    text: str
```

The listener receives nothing, and both the node and Kodora say why, in the
Logs tab:

```text
[listener] error[KD0401] in node `listener`: type mismatch on topic `/chatter`: node `talker` publishes Chatter(text: str, count: int), but this subscriber expects Chatter(text: str).
[listener] Fix: use the same message definition on both sides (same name, same fields in the same order, same types).
warning[KD1103]: type mismatch on /chatter: `talker` publishes Chatter(text: str, count: int), but `listener` expects Chatter(text: str)
  use the same message type on both sides (same name, same fields in the same order)
```

This is why messages live in `messages.py`, imported by every node.

### A node that crashes

In `shouter.py`, write `message.txt` instead of `message.text`. At the first
message, the node stops with the usual Python traceback, and the other nodes
keep running:

```text
[shouter ]   File "…/my_robot/nodes/shouter.py", line 17, in on_chatter
[shouter ]     text = message.txt.upper() + "!" * node.params["exclamations"]
[shouter ]            ^^^^^^^^^^^
[shouter ] AttributeError: 'Chatter' object has no attribute 'txt'. Did you mean: 'text'?
[shouter ] node `shouter` exited with code 1 (the other nodes keep running)
```

`shouter` is no longer in `kd node list`. Fix the line, then restart the
robot.

### Summary

| What you see | Code | Usual cause |
|---|---|---|
| A node listens to a topic that nobody publishes, with a close name | KD1101 | a typo in a topic name |
| A node listens to a topic that nobody publishes | KD1102 | the publisher is not in `robot.yaml`, or has crashed |
| Type mismatch on a topic | KD0401, KD1103 | two definitions of the same message |
| Two nodes with the same name | KD1104 | a script started by hand while `kd run` runs it too |
| `node … exited with code 1` | | an exception in the node: read the traceback above it |
| `no robot is running` | KD0709 | the robot of this folder is stopped: ▶ Start it |

## 7. A simulated mobile robot

Click **◀ Projects** to go back to the home screen. Choose **Mobile robot**,
name it `rover`, click **Create the project**, then **▶ Start** (in a
terminal: `kd new rover --template mobile-robot`, `cd rover`, `kd run`).

The app shows the **Robot** tab: a car with a lidar (the rays) drives in a
room and turns away from obstacles. It is made of real parts: a 2WD acrylic
chassis, two gear motors with encoders and their wheels, a motor driver,
two 18650 batteries, a 5 V regulator, a Raspberry Pi 4 and an RPLIDAR A1.
Its top speed, its lidar's range and rate come from their specifications.
`main.py` drives it.

- The arrow keys (or WASD, ZQSD) drive the robot: the keyboard takes over
  from the code while a key is pressed.
- Drag to move the view, scroll to zoom, double-click to see the whole
  world.
- **3D**, at the bottom left, shows the world and the parts in 3D: drag to
  turn around it, right-drag to move, scroll to zoom. The simulation stays
  flat: the lidar sees in a plane, and the obstacles get a height only to
  be shown.
- The **Build** tab shows the robot's parts: click one to see its card
  (where it is, its specifications and their sources), drag it to move it,
  drop new ones from the library on the left. Its status bar says what
  the robot weighs and costs, and whether the real one would work (see
  [Would the real robot work?](#would-the-real-robot-work) below).

`robot.yaml` lists the parts under `parts:`, each `on:` another (the first
one, `base`, by default) and `at:` a point of it:

```yaml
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
```

`main.py` gets one handle per part: `robot.lidar`, `robot.base`...

```python
from kodora import Robot

robot = Robot()
robot.param("speed", 0.3)  # m/s
robot.param("safe_distance", 0.5)  # m


@robot.every(seconds=0.1)
def drive() -> None:
    # The closest obstacle in front of the lidar, within 60 degrees.
    if robot.lidar.closest(60) < robot.params["safe_distance"]:
        robot.base.drive(0.0, 1.0)  # turn left on the spot (1 rad/s)
    else:
        robot.base.drive(robot.params["speed"])  # go straight


robot.spin()
```

| Code                                   | What it does                                                      |
|----------------------------------------|-------------------------------------------------------------------|
| `robot.base.drive(0.3, 0.5)`           | drive at 0.3 m/s while turning left at 0.5 rad/s                  |
| `robot.base.stop()`                    | stop                                                              |
| `robot.base.pose`                      | where the wheels say the robot is: `.x`, `.y` (m), `.yaw` (rad)   |
| `robot.base.max_speed`                 | its top speed, from its battery, motors and wheels (m/s)          |
| `robot.lidar.closest(60)`              | the closest thing in front of the lidar, within 60 degrees (m)    |
| `robot.lidar.closest(60, towards=90)`  | the same on its left                                              |
| `robot.lidar.distance(-90)`            | what the lidar sees on its right (m)                              |
| `robot.lidar.scan`                     | its latest turn: a `LaserScan`                                    |
| `robot.sonar.range`                    | what a distance sensor sees (m), `math.inf` when nothing          |
| `robot.imu.heading`                    | where an IMU says the robot heads (degrees)                       |

A part that cannot do what the code asks says which one can:

```text
[main] kodora._errors.PartError: [KD1212] `robot.pi` is a raspberry-pi-4b (computer): it cannot do this.
Fix: `robot.base` drives the robot
```

The robot is a node, `main`: `robot.every`, `robot.param` and
`robot.subscribe` work as on any node. The parts that talk are nodes too,
named as in `robot.yaml`, and the messages go straight from them to `main`:

| Topic      | Message     | Node    | What it is                                                    |
|------------|-------------|---------|---------------------------------------------------------------|
| `cmd_vel`  | `Twist`     | `base`  | the speed to drive at: `Twist.drive(speed, turn)`             |
| `odom`     | `Odometry`  | `base`  | where the encoders say the robot is (it drifts, as for real)  |
| `scan`     | `LaserScan` | `lidar` | the lidar: about 5.5 turns per second, distances in m         |
| `sim/pose` | `Pose`      | -       | where the robot really is (only in the simulator)             |

From a terminal, in the `rover` folder:

```console
> kd node list
NODE   PROGRAM                                PUBLISHES  LISTENS TO
base   drive: jga25-370-encoder + wheel-65mm  /odom      /cmd_vel
lidar  part: rplidar-a1                       /scan      -
main   main.py                                /cmd_vel   /scan
> kd topic echo scan --once
--- /scan (LaserScan from lidar)
angle_min: -3.141592653589793
angle_max: 3.1372743131724876
range_min: 0.15
range_max: 12.0
ranges: [2.022316826595738, 1.9670862965481042, 2.004791731398507, 1.995893701485076, 2.025114760549862, 1.9965855491055111, 2.064953215173763, 2.035488603344156, 2.0102455796386707, 2.018389297089471, ... (1455 items)]
```

Angles are in radians: 0 is straight ahead, positive angles are to the left.
Make the robot faster, then put it back at its start:

```console
> kd param set main.speed 0.5
main.speed: 0.3 → 0.5
(changed while the robot runs: robot.yaml is not modified)
> kd service call sim/reset
Called /sim/reset: done (`_sim` answered Empty).
> kd topic echo sim/pose --once
--- /sim/pose (Pose from _sim)
position:
  x: 1.0218423225974975
  y: 1.014943136868622
  z: 0.0
orientation:
  x: 0.0
  y: 0.0
  z: 0.6000000000000001
```

(`orientation.z` is the heading, the *yaw*, in radians. `_sim` is the
simulator's own node: hidden, `kd node list --all` shows it.) The robot
cannot go faster than its parts: `kd run` says why.

```text
[sim ] base: top speed 0.33 m/s, turns at up to 3.7 rad/s
[sim ]   because 7.2 V from the battery `battery` less 1.8 V lost in the L298N dual motor driver (board) = 5.4 V on 6 V motors: 97 rpm × π × 0.065 m = 0.33 m/s
```

### Would the real robot work?

The simulator runs whatever the parts are, even a Raspberry Pi on a 7.2 V
battery. `kd parts --check` reads the parts as an electronics teacher
would: voltages, currents, ports, I²C addresses, servos strong enough,
how long the battery lasts. The rover is wired as a real one should be:

```console
> kd parts --check
robot: 0.74 kg, about 225 EUR, `battery` lasts about 1.5 h (1.7 A)
No problem found: wired like this, the real robot should work.
```

In `robot.yaml`, power the Pi straight from the battery (`pi: { …, power:
battery }`) and check again:

```console
> kd parts --check
warning[KD1250]: `pi` (Raspberry Pi 4 Model B) gets 7.2 V from the battery `battery`, more than 5.1 V: it may burn
  fix: power it through a regulator set to 5.1 V (an LM2596, `voltage:`)
robot: 0.74 kg, about 225 EUR, `battery` lasts about 1.4 h (1.9 A)
1 problem: the simulated robot runs, the real one may not.
```

`kd run` prints the same warnings when it starts, and the **Build** tab
shows them in its status bar and on the card of the part (put
`power: regulator` back). `power:` says what powers a part, `port:` which
board it talks to (`pi.usb`, `pi.i2c`, `pi.gpio`…): both are on the
card. Then the list of what to buy:

```console
> kd parts --shopping-list
QTY  PART                 NAME                                              EACH     TOTAL
1    chassis-2wd-acrylic  2WD acrylic chassis (robot car kit)               ~12 EUR  ~12 EUR
2    jga25-370-encoder    JGA25-370 gear motor with encoder (6 V, 108 rpm)  ~12 EUR  ~24 EUR
2    wheel-65mm           65 mm rubber wheel                                ~2 EUR   ~4 EUR
1    ball-caster          Ball caster with a 3/4" metal ball (Pololu)       ~4 EUR   ~4 EUR
1    rplidar-a1           Slamtec RPLIDAR A1                                ~99 EUR  ~99 EUR
1    raspberry-pi-4b      Raspberry Pi 4 Model B                            ~60 EUR  ~60 EUR
1    l298n                L298N dual motor driver (board)                   ~4 EUR   ~4 EUR
1    holder-2x18650       2×18650 Li-ion pack (2S)                          ~15 EUR  ~15 EUR
1    lm2596               LM2596 step-down converter (board)                ~3 EUR   ~3 EUR

Total: about 225 EUR (indicative prices; `~`: estimated).
`kd parts --shopping-list --csv > shopping-list.csv` makes a file for a spreadsheet.
```

(The Build tab's **🛒 Shopping list** button writes `shopping-list.csv` in
the project.) The values come from the parts' files, with their sources;
`kd parts raspberry-pi-4b` shows them. The codes are listed in
[parts/README.md](../parts/README.md#checks-and-the-shopping-list).

### Add a ready-made node

Kodora comes with ready-made nodes: avoid obstacles, follow a wall, go to a
point, patrol, wander, and a safety stop. The safety stop lets the speed
commands through, but stops the robot when an obstacle is too close where
it drives. Let's put it between `main` and the robot.

In the **Graph** tab, press **Shift+A**, type `safety` and press Enter.
`safety_stop` appears, with a warning: nobody publishes `/cmd_vel/in`,
which it listens to. Draw a wire from the `/cmd_vel` output of `main` (on
the right of its card) to the `/cmd_vel/in` input of `safety_stop`. A wire
is a topic, so Kodora renames one: as `safety_stop` publishes `/cmd_vel`
itself, `main` moves to `/cmd_vel/in`, and the app says so:

```text
✔ `main` now publishes on /cmd_vel/in (instead of /cmd_vel), and no longer reaches `base`: restart to apply
```

`robot.yaml` now has:

```yaml
nodes:
  main:
    run: main.py
    params:
      speed: 0.3            # m/s
      safe_distance: 0.5    # m
    topics:
      cmd_vel: cmd_vel/in
  safety_stop:
    use: safety_stop
```

`use: safety_stop` runs the ready-made node, and `topics:` renames a topic
of a node without touching its code. Click **↻ Restart**.

`main` turns away at 0.5 m, before the safety stop has to act. To see it
act, click the `safe_distance` field of `main`, type `0.2` and press
Enter: `main` now drives too close, and `safety_stop` stops it.

![The Graph tab of the rover: main publishes on /cmd_vel/in, safety_stop listens to it and to /scan, and publishes /cmd_vel for the base](images/tutorial-safety.png)

```text
[main       ] parameter `safe_distance` changed to 0.2
[safety_stop] stopped: obstacle at 0.34 m
```

The robot may still turn on the spot, which lets `main` get it away.
Press Ctrl+Z to put `safe_distance` back to 0.5.

To read or change the code of a ready-made node, select it and press N:
**Copy into my project** writes its code into `nodes/` and makes the node
run it (`run:` instead of `use:`). From a terminal, `kd catalog` lists the
ready-made nodes, and `kd catalog NODE` tells more about one:

```console
> kd catalog safety_stop
Safety stop (use: safety_stop)
Lets speed commands through, but stops the robot when an obstacle is too close where it drives. Put it between a node and the robot.

LISTENS TO  TYPE
cmd_vel/in  Twist      the speed commands to check
scan        LaserScan  the lidar

PUBLISHES  TYPE
cmd_vel    Twist  the speed commands, stopped near obstacles

PARAMETER      DEFAULT  RANGE
stop_distance  0.35 m   0.1 to 2  stops when an obstacle is closer

Add it to robot.yaml:

  nodes:
    safety_stop:
      use: safety_stop

To change its code, copy it into your project: kd catalog safety_stop --copy
```

### Make it smarter

`main.py` always turns left when something is in front. In the Code tab,
make it turn toward the side with more room:

```python
@robot.every(seconds=0.1)
def drive() -> None:
    if robot.lidar.closest(60) < robot.params["safe_distance"]:
        # Turn toward the side with more room: left is positive.
        left = robot.lidar.closest(60, towards=60)
        right = robot.lidar.closest(60, towards=-60)
        robot.base.drive(0.0, 1.0 if left > right else -1.0)
    else:
        robot.base.drive(robot.params["speed"])
```

Restart the robot and watch it turn both ways. When the robot hits
something, the simulator says so in the logs:

```text
[sim  ] bump! the robot hit an obstacle at (2.69, 2.35)
```

Try smaller values of `safe_distance` and `stop_distance` in the Graph tab,
and keep an eye on the Logs tab: who stops the robot first, `main`,
`safety_stop` or a wall?

### Change the world

The world is `worlds/room.yaml`, in meters: move the boxes, add cylinders and
walls, then restart. In `robot.yaml`, `world: worlds/maze.yaml` loads a world
drawn as an image (`worlds/maze.png`, dark pixels are obstacles): draw your
own with any paint program.

> **Ideas**: slow down when an obstacle gets close (`robot.base.max_speed`
> is its top speed); replace `main` with the ready-made `wall_follower` or
> `wander`; compare `robot.base.pose` with `sim/pose` to see the drift of
> the wheels; drive the robot back to its start.

### An arm instead of a car

A robot does not have to drive. Create an arm of three servos, made of real
parts:

```console
> kd new arm --template robot-arm
> cd arm
> kd run
kodora 0.5.0 · robot `arm` · 1 node(s) + simulator · router 127.0.0.1:42509
[sim ] world worlds/table.yaml (3 × 2 m), robot at (1.5, 1.0)
[sim ] the robot stays where it is: only wheels on motors, on both sides, drive it
[sim ] robot: 0.81 kg, about 117 EUR, `battery` lasts about 1.0 h (2.4 A)
[main] started (main.py)
[main] shoulder at -49°, elbow at 67°
[main] shoulder at -6°, elbow at -15°
```

In the app, the arm is a project template too. The **Robot** tab shows it
up close, with where each servo is; in 3D, the arm sweeps. A part on a
servo is on its horn: it turns with it, and so do the parts on it.

`main.py` turns the servos by their names in `robot.yaml`:

```python
robot.shoulder.angle = 60 * math.sin(phase)  # degrees, 0 in the middle
```

| Code                          | What it does                                                    |
|-------------------------------|-----------------------------------------------------------------|
| `robot.shoulder.angle = 45`   | turn the servo to 45° (it gets there at its own speed)          |
| `robot.shoulder.angle`        | where the servo is (degrees), `None` before the first measure   |
| `robot.shoulder.asked`        | the last angle the code asked                                   |
| `robot.shoulder.max_angle`    | how far it turns each way (degrees): 90 for the MG996R          |

Each servo is a node that listens to `/<servo>/angle` (`Float64`, in
radians), and the simulator publishes where they all are on
`/joint_states`:

```console
> kd node list
NODE      PROGRAM       PUBLISHES                                  LISTENS TO
elbow     part: mg996r  -                                          /elbow/angle
main      main.py       /shoulder/angle /elbow/angle /wrist/angle  /joint_states
shoulder  part: mg996r  -                                          /shoulder/angle
wrist     part: mg996r  -                                          /wrist/angle
> kd topic echo joint_states --once
--- /joint_states (JointState from _sim)
name: ["shoulder", "elbow", "wrist"]
position: [0.5234303566660942, -1.0578226826607176, -0.6046645986559845]
```

A servo asked beyond its travel stops at its end, and `kd run` says so
once. Its speed comes from its datasheet (the MG996R turns 60° in
0.17 s). The simulation is kinematic: no gravity, no forces. Whether the
real servos hold what they carry is for `kd parts --check` (the arm
stretched out, the worst case).

A lidar on a servo is a turret: it scans from where the servo turns it.

## 8. Several computers

A robot often runs on one computer (a Raspberry Pi on the robot) and is
watched from another (your PC). Add `network: true` to `robot.yaml`, then
click **■ Stop** and **▶ Start** (the network is chosen when the robot
starts), or start it in a terminal with `kd run --network`:

```console
> kd run --network
kodora 0.0.1 · robot `rover` · 1 node(s) + simulator · router 127.0.0.1:7447
network: anyone on the local network can see and control this robot (address 192.168.1.20)
         from another computer: `kd robots`, `kd view --robot rover`, or `--robot 192.168.1.20`
```

On Windows, the firewall may ask whether to allow Kodora: allow it on
private networks.

On the other computer, Kodora must be installed, but the project is not
needed:

```console
> kd robots
ROBOT  ADDRESS       VERSION       NODES                  COMPUTER
rover  192.168.1.20  kodora 0.0.1  1 node(s) + simulator  raspberrypi
> kd node list --robot rover
NODE   PROGRAM                                PUBLISHES  LISTENS TO
base   drive: jga25-370-encoder + wheel-65mm  /odom      /cmd_vel
lidar  part: rplidar-a1                       /scan      -
main   main.py                                /cmd_vel   /scan
> kd view --robot rover
```

`--robot` works with every command that looks at a running robot: `kd topic
echo scan --robot rover`, `kd param set main.speed 0.4 --robot rover`, and
so on.

- Anyone on the network can see and control the robot: use `--network` on
  networks you trust.
- If `kd robots` finds nothing (some school Wi-Fi networks block discovery),
  use the address that `kd run --network` prints: `--robot 192.168.1.20`.
- Two robots on the same network stay separate: choose one by its name.

## 9. Cheat sheet

### The app

| Button or tab | What it does |
|---|---|
| **▶ Start** | start the robot (the first time, Kodora prepares the project) |
| **■ Stop** | stop it |
| **↻ Restart** | start it again with your changes to `robot.yaml` and the nodes |
| **◀ Projects** | back to the home screen: new project, open a project, recent projects |
| **Robot** | the simulated robot, from above or in 3D; drive it with the arrow keys (or WASD, ZQSD) |
| **Graph** | the nodes and the topics between them: add, wire and set them up (keys below) |
| **Code** | the files of the project; Ctrl+S saves and checks the syntax |
| **Topics** | every topic with its type and rate; click one for its messages |
| **Logs** | the output of the nodes, filtered by node, by text or by problems |

### The Graph tab

| Key or mouse | What it does |
|---|---|
| wheel, or pinch | zoom |
| drag the background | move the view; Home shows everything |
| Shift+A, or right-click | the Add menu, under the mouse: a ready-made node or a new Python node |
| click, Shift+click | select a node, or several; drag them to move them |
| drag from an output to an input | wire them: the input listens to the output's topic |
| drag a wire off an input, or select it and press X | remove the wire |
| X or Delete | remove the selected nodes (their files stay) |
| H | fold or unfold the selected nodes |
| drag a field, or click it | change a parameter (Shift: finer), or type its value |
| right-click a field | put the parameter back to the value of its code |
| N | the side panel: services, renamed topics, code |
| Ctrl+Z, Ctrl+Shift+Z | undo, redo a change of `robot.yaml` |

Wires apply at the next ↻ Restart. A parameter changed while the robot runs
is set in the node at once and saved in `robot.yaml`.

### Python

| Code | What it does |
|---|---|
| `node = Node("name")` | create the node (same name as in `robot.yaml`) |
| `pub = node.publisher("topic", Type)` | publish `Type` messages on a topic... |
| `pub.publish(Type(...))` | ...one at a time |
| `@node.subscribe("topic")` | call the function with each message; the type comes from its annotation |
| `@node.every(seconds=0.5)` | call the function regularly |
| `node.param("name", default)` | declare a parameter (`robot.yaml` wins over the default) |
| `node.params["name"]` | its current value |
| `@node.on_param("name")` | call the function with the new value when it changes |
| `@node.service("name")` | answer a service; request and answer types come from the annotations |
| `node.call("name", request, returns=Type)` | call a service of another node |
| `node.spin()` | run until the robot stops (last line of the node) |
| `@msg class Name: field: type` | a message: `bool`, `int`, `float`, `str`, `bytes`, `list[...]`, other messages |
| `from kodora.msgs import Twist, LaserScan, Odometry, Pose, Empty` | the standard messages (also `Float64`, `JointState`, `Range`, `Imu`) |

### Commands

| Command | What it does |
|---|---|
| `kd app` | open the Kodora app |
| `kd new NAME [--template mobile-robot]` | create a project |
| `kd run [--headless] [--network]` | start the robot (Ctrl+C to stop) |
| `kd restart` / `kd stop` | restart or stop the robot of this folder |
| `kd doctor` | check the setup; while the robot runs, also its nodes and problems |
| `kd node list` | the nodes, with what they publish, listen to and offer |
| `kd topic list` | the topics, with their type, rate and nodes |
| `kd topic echo TOPIC [--once]` | print the messages of a topic |
| `kd topic hz TOPIC` | measure its rate |
| `kd topic pub TOPIC "{...}"` | publish messages (10 per second, or `--once`) |
| `kd param list` / `get NODE.PARAM` / `set NODE.PARAM VALUE` | see and change the parameters |
| `kd service list` / `call NAME ["{...}"]` | see and call the services |
| `kd catalog [NODE] [--copy]` | the ready-made nodes; `--copy` puts one's code into the project |
| `kd view` | open the window of the robot |
| `kd robots` | the robots of the local network |
| `--robot NAME` or `--robot ADDRESS` | look at a robot of the network |

Every error has a code (`KD0401`, `KD1101`…) and a `fix:` line that says what
to do.
