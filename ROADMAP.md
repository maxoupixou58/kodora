# Kodora — Roadmap

No dates: Kodora is built by one maintainer, at a variable pace. Each
milestone ends with a clear **done when** check. Milestones are done in order;
a milestone is not started before the previous one is done.

Rule for every milestone: tests for every feature, CI green on Windows and
Linux.

---

## v0.1 — MVP: "Hello, pub/sub" (Windows in minutes)

**Status: done** (tested on a fresh Windows PC; installed from the wheels
built by the CI until the first PyPI release).

**Goal**: prove the core promise on the smallest possible scope. Two Python
nodes talk to each other on a fresh Windows machine, in a few minutes, with
no compiler and no ROS installed.

Scope:

- Rust core: nodes, publishers, subscribers over Zenoh (local machine).
- Messages defined in code: Python dataclasses (`@msg`), serialized
  automatically. (Rust structs as user messages moved to "Later".)
- Python API (PyO3 + maturin), published as prebuilt wheels for Windows and
  Linux.
- `kodora` CLI (Rust), with the short alias `kd`:
  - `kodora new <name>`: creates a project with two example nodes and a
    `robot.yaml`.
  - `kodora run`: starts the nodes listed in `robot.yaml`, with colored,
    prefixed logs.
  - `kodora doctor`: checks the environment and prints what to fix.
- `robot.yaml` v0: list of nodes and their parameters.
- Clear errors for the first common mistakes: message type mismatch on a
  topic, node script not found, invalid `robot.yaml`.
- CI: build and test on Windows and Linux, build wheels.

**Done when**: on a fresh Windows machine with only uv installed, a user goes
from install to two nodes exchanging messages in **under 5 minutes**,
following a README of fewer than 10 commands.

Not in v0.1: simulator, debug window, services, ROS 2, macOS, multiple machines.

---

## v0.2 — "My first robot" (2D simulation)

**Status: done** (tested on a Windows PC).

- Built-in 2D simulator in Rust: differential-drive robot with simple
  kinematics, 360° lidar, odometry that drifts, light noise (can be turned
  off). Worlds in YAML (walls, boxes, cylinders) or drawn as a PNG image.
- Standard messages, simplified but not limited to 2D: `Vector3`, `Twist`,
  `Pose`, `Odometry`, `LaserScan`, with shortcuts (`Twist.drive`,
  `scan.ranges_between`). `Image` comes with a camera.
- Simulator window (a native application, not the browser): the world, the
  robot, its lidar; keyboard driving takes over from the nodes.
- `robot.yaml` declares the simulator; `kd run` starts it with its window
  (`--headless` without).
- `kodora new --template mobile-robot`, with an obstacle-avoidance example.
- One robot per simulation.

**Done when**: the "first five minutes" experience of VISION.md works, and a
student can write an obstacle-avoidance node in Python in under an hour.

---

## v0.3 — Introspection and debugging

**Status: in progress**: everything below is built; the end-of-milestone
tests on a Windows PC and on two computers remain.

- Every node describes itself on the network: what it publishes and listens
  to (with the types), its services and its parameters. The tools read these
  descriptions; nothing is central but the router.
- CLI: `kd node list`, `kd topic list | echo | hz | pub` (any message is
  decoded without the node's code; `pub` takes the type from the nodes using
  the topic), `kd service list | call`, `kd param list | get | set`.
- Services (request/response, with a timeout) and parameters changed while
  the robot runs: `@node.service`, `node.call`, `node.param`,
  `@node.on_param`.
- Diagnosis: `kd run` warns about a topic nobody publishes (with "did you
  mean"), types that differ on a topic, and two nodes with the same name;
  `kd doctor` adds a report of the running robot.
- Debug window (`kd view`, a native application, opened by `kd run` for every
  project): Graph (nodes, topics and problems; click a node to change its
  parameters and call its services), Topics (types, rates, live messages),
  Logs (the output of every node, filtered), Robot (the simulator, when there
  is one).
- Several computers on the same network: `kd run --network`, `kd robots`,
  `--robot NAME|ADDRESS`. Robots on the same network stay separate.

Moved out: QoS negotiation to v0.6 (it matters with ROS 2); running the nodes
of a PC on a robot of the network (`kd run --join`) to v0.7, with real
hardware; an access key for robots visible on the network to "Later".

**Done when**: every common "why don't my nodes talk?" situation produces an
explicit message, and the debug window shows the whole running system.

---

## v0.4 — "Kodora without a terminal" (the interface)

**Status: done** (tested on a Windows PC, installed with the installer that
the CI builds): version 0.4.0, tagged `v0.4.0`. Not on PyPI yet and no
public release.

Today a student types commands and edits `robot.yaml`, worlds and Python
files in a separate editor. v0.4 removes the terminal from that path.
`robot.yaml`, worlds and Python files stay the reference: the window reads
and writes them (keeping comments), and the CLI stays for those who prefer
it.

- Home screen: a new project from a gallery of templates, open a project,
  recent projects (`kd app`, and a Start menu shortcut on Windows).
- Project window: ▶ Start, ■ Stop, ↻ Restart; after a change, a banner offers
  to restart the robot.
- Windows installer (`.exe`, per user, no administrator rights): bundles uv
  and the Kodora wheel, adds `kd` to the PATH and a Start menu shortcut.
  Unsigned until the public release.
- Code tab: the project's files with Python and YAML highlighting, line
  numbers, Ctrl+S, syntax errors shown at their line, a click on a traceback
  in Logs opens the file at that line.
- Ready-made nodes provided by Kodora (`use: avoid` in `robot.yaml`):
  `avoid`, `wall_follower`, `go_to`, `patrol`, `wander`, `safety_stop`, and
  "Copy into my project". Their catalogue is designed as the seed of the v0.5
  parts library: a part will bring its nodes the same way.
- Editable graph: add a ready-made node or a new Python node, delete one,
  wire an output to an input (written as a `topics:` rename in
  `robot.yaml`), save parameters to `robot.yaml`. The graph is shown while the
  robot is stopped: Python's `ast` reads a node's topics, parameters and
  services without running it.
- The graph as a node editor, used like Blender's, with a look of its own:
  a 2D space that zooms and moves with the mouse or a touchpad; nodes are
  cards that unfold to show their outputs (right), parameters (fields
  dragged or typed, set live while the robot runs and saved to
  `robot.yaml`) and inputs (left), with each topic's rate and latest value;
  a wire is a topic, drawn as in a control block diagram: at right angles,
  around the nodes, feedback loops below them with the topic's name. Then
  Blender's tools: the Add menu (Shift+A or a right click, with a search),
  select several nodes (Shift+click) and move them together, delete a node
  or a wire (X), fold (H), undo and redo (Ctrl+Z, Ctrl+Shift+Z), positions
  kept per project (`.kodora/graph.json`).

Moved out: the world editor to v0.5, where it is built in 3D with the robot
builder; ROS 2 to v0.6; block programming (Blockly) to "Later".

**Done when**: a student, without opening a terminal, installs Kodora with
the installer, creates the mobile robot, adds a ready-made node and wires it,
changes a node's code, starts the robot and debugs it.

---

## v0.5 — "Build your robot" (parts library and 3D builder)

**Status: done**: version 0.5.0, tagged `v0.5.0`. Tested on Linux (the Rust
and Python tests, the window on a virtual screen) and by the CI on Windows
and Linux; not yet tried by hand on a Windows PC. Not on PyPI yet and no
public release. What it does not do yet is listed under R6 below.

The prototype of the 3D view came first: the Robot
tab shows the simulated world and robot in 3D (blocks with flat shading,
an orbit camera, the block under the pointer named), drawn with egui's
painter and no new dependency. Its cost is small: under 100 faces for the
template worlds once the cells of a map image are joined into
rectangles, a fraction of a millisecond per frame.

Block 1, the parts library, is done: 30 parts in `parts/` (one YAML file
each, built into the program by the new crate `kodora-parts`), every value
with its unit and its source, checked by a test; `kd parts` lists, shows and
searches them, and a project can add its own in its `parts/` folder. No
part is `checked` yet: the values come from the makers' and sellers' pages
found on the web, and nobody has compared them with the datasheets.

Block 2, the robot made of parts, is done: a `parts:` section in robot.yaml
(format in `parts/README.md`) builds the robot, and the simulator follows
it. Its outline is a polygon that holds every part (collisions, and turns
blocked when the outline would hit something); the top speed comes from
the battery, the driver's voltage drop, the motors and the wheels, and
`kd run` explains the calculation; each lidar scans from where it is, with
its own range, rate and noise; encoders give odometry in their steps, and
motors without encoders give no `/odom`. Each part that talks is a node
of its own (`base`, `lidar`), renamed with `topics:`, and the graph shows
them before the robot starts; the hidden `_sim` node keeps `/sim/pose`,
`/sim/reset` and the keyboard. The Robot tab draws the parts from above
and in 3D (wheels are cylinders lying along their axle).

Block 5 started before blocks 3 and 4: the Build tab, first step. The
library is on the left (by category, with a search), the robot in 3D in the
middle. A part dragged from the library is shown where it would go, and
dropped on the chassis it is written in robot.yaml's `parts:` (on a grid of
5 mm, with a name no node or part has); Ctrl+Z undoes it. A caster goes on
the chassis's caster mount; motors and wheels still come with the drive,
written by hand.

**Revised plan: any robot, prototyped in 10 minutes.** Building only cars
was too narrow: the builder must make any robot, an arm or something
stranger. The blocks that remain become:

- **R1, done.** The library by generic type (Sensors › Accelerometers
  (IMU), then the models by their technical names), and the basic forms
  in the 3D view: boxes, cylinders, spheres, tori, pyramids and cones,
  each turned freely in 3D and found by the pointer.
- **R2, done.** A new `parts:` format. No chassis is required: the first
  part is the reference, as the fixed part of a CAD assembly. Each part
  says what it is fixed `on:` (the reference by default), `at:` and
  `turn:` (degrees, in 3D). Being on a motor or a servo is being on its
  output: these are the robot's joints. Basic shapes (`shape: box`, with
  their sizes and a material that gives their mass) stand beside the
  parts. `drive:` goes: the drive is found from wheels on motors, left and
  right, touching the floor, and `kd run` says why wheels do not drive.
  The Build tab follows: the first part dropped is the base (a kit or a
  shape of the library's Shapes), a motor goes on a free mount or stands
  on the top (turned on the right), a wheel on the closest motor without
  one, and a motor's only driver powers it.
- **R3.** The Build tab, to prototype fast, and mechanisms:
  - **R3a, done.** A click selects a part (drawn with orange edges) and
    opens its card on the right: what it is and what it is on, where it
    is and how it is turned (millimeters and degrees, dragged or typed;
    the robot follows while a field is dragged), a shape's sizes,
    material and colour, what powers it, its specifications with their
    sources. X removes it with the parts on it, R turns it on itself
    (Shift+R: 15°), Shift+D copies it with the parts on it (the copy
    follows the pointer until a click puts it down), M adds its mirror
    image on the other side: the second motor of a car, with its wheel,
    at the kit's other mount. Ctrl+Z undoes each in one step.
  - **R3b, done.** A part dropped on any face of another is fixed `on:`
    it, against the face under the pointer, on a grid of 5 mm (1 mm
    where 5 would put it off the face): on a top it stands, under a
    plate it hangs, against a side a sensor looks out of it and a
    motor's shaft comes out of it, any other part puts its bottom
    against it. A motor still takes a free motor mount of a kit, a wheel
    the motor under the pointer. A part selected is moved by dragging
    it, with the parts on it; a copy keeps how it was turned on a face
    that faces the same way.
  - **R3c, done.** Mechanical joints, the eleven standard joints of
    kinematic diagrams (ISO 3952): fixed, revolute, prismatic,
    cylindrical, helical, spherical, universal, planar, sphere-cylinder,
    cylinder-plane and sphere-plane. `joint:` with its type, its axis
    (x, y or z of the part), where it is on the part (a lid turns around
    its edge), its range and its start; the parts on it move with it. A
    part on a motor or a servo turns with its output, within the servo's
    travel. In the Build tab, a part with a joint is dragged to move its
    joint (Ctrl+drag moves the part); its card has the joint's type,
    axis, a slider for each motion and its limits.
  - **R3d, done.** Closed mechanisms (crank and slider, four-bar
    linkage, gripper): `link:` joins a part to another than the one it is
    on, at a point of that part, with one of the eleven joints. A solver
    (damped least squares, from the parts placed assembled, step by step
    so that a linkage keeps its branch) keeps the loops closed: the joints
    whose `start:` is written drive, the others follow. The status bar
    shows the mobility and the degree of hyperstatism, from the rank of
    the links' equations; the card links a part and picks the point on
    the robot.
- **R4, done.** `main.py` and the `robot` object: `robot = Robot()` gives
  one handle per part of robot.yaml (`robot.lidar.closest(60)`,
  `robot.base.drive(0.3)`, `robot.base.pose`); a part asked what it
  cannot do says which part can. The graph shows the topics of the parts
  `main.py` uses before the robot runs. The mobile robot template is a car
  of real parts (chassis kit, motors with encoders, driver, batteries,
  Raspberry Pi, RPLIDAR A1) driven by `main.py`; the empty template starts
  from nothing, built in the Build tab.
- **R5, done.** The checks (KD1250 to KD1262): voltages through
  regulators and drivers, what powers each part, currents of drivers,
  batteries and regulators, a driver's outputs, ports, I²C addresses,
  logic levels, a computer for the parts that talk, each servo's torque
  against what it carries at its distance (the masses of the materials
  count), battery life. `kd parts --check`, `kd run` and the Build tab
  (status bar, the part's card, a `port:` list) show them; `kd parts
  --shopping-list` (`--csv`) and the Build tab's button list what to buy.
- **R6, servos done.** Servos turned in the simulator (kinematic joints:
  no gravity, no forces, no 3D collisions): one node per servo on
  `/<servo>/angle`, at the speed of its datasheet, within its travel; the
  angles of all of them on `/joint_states`; the parts on a servo, and a
  lidar on it (a turret), turn with it, in 2D and 3D. `robot.shoulder.angle
  = 45` in `main.py`. New standard messages `Float64`, `JointState`,
  `Range`, `Imu`. A robot-arm template (three MG996R on a PCA9685).
  Distance sensors (`/<sensor>/range`, `robot.sonar.range`, their cones in
  the window) and IMUs (`/imu`, `robot.imu.heading`) in the simulator. Not
  yet: a servo in a closed loop (a gripper whose fingers are linked) is
  not turned; the world editor; cameras, line sensors and bumpers.

**Goal**: a student builds their robot from real parts with industry
references, in a simplified 3D digital twin made of coloured blocks, then
codes it. **Choosing the hardware gives the software**: each part brings its
simulated model, its topics and its nodes. See VISION.md §4.

What the student does:

1. Starts from nothing: the first part placed (a chassis kit, or a basic
   shape of adjustable size: a plate, a bar, a cylinder) is the reference
   the others are fixed on, directly or through motors and servos.
2. Browses the library by type (Sensors › Lidars › RPLIDAR A1), or
   searches it. Each part has a card: its shape, its key specifications
   (with units and sources) and an indicative price.
3. Places the parts on the chassis in a 3D view (move, rotate, snap to
   mounting points).
4. Connects each part to a port of a board, in a list (USB, I²C, UART, PWM,
   GPIO). Kodora checks the assembly and explains each problem in a warning:
   voltage and logic levels, free pins, I²C address conflicts, total current,
   the voltage drop of a motor driver, battery life. The robot still runs.
5. Starts the robot: the simulator builds it from its parts (real top speed,
   lidar range, rate and noise, sensor positions, size and mass). The graph
   already shows the topics and nodes of every part.
6. Codes it. An optional `main.py` gets a `robot` object with one handle per
   part: `robot.lidar.closest()`, `robot.base.drive(0.2, 0)`,
   `robot.turret.angle = 45`. `main` is a normal node: messages go directly
   from node to node, nothing is relayed through it. More nodes can be added
   and wired as in v0.4.
7. Exports the shopping list: parts, quantities and indicative prices (CSV).

```yaml
# robot.yaml (the format of R2; ports are checked from R5)
parts:
  base:        { part: chassis-2wd-acrylic }
  motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }
  motor_right: { part: jga25-370-encoder, at: motor_right, power: driver }
  wheel_left:  { part: wheel-65mm, on: motor_left }
  wheel_right: { part: wheel-65mm, on: motor_right }
  driver:  { part: l298n, at: [-0.06, 0, 0], power: battery, port: pi.gpio }
  battery: { part: holder-2x18650, at: [-0.02, 0.04, 0] }
  caster:  { part: ball-caster, at: caster }
  pi:      { part: raspberry-pi-4b, at: [0, -0.03, 0.03] }
  lidar:   { part: rplidar-a1, at: [0.04, 0, 0.05], port: pi.usb }
nodes:
  main: { run: main.py }
```

Scope:

- A `parts:` section in `robot.yaml`. Parts and nodes live side by side: a
  part brings nodes, the student adds their own.
- The parts library: one YAML file per part in the Kodora repository,
  shipped with Kodora. The CI checks every file: each value has a unit and a
  source (a datasheet link), unknown values are marked "estimated", shapes and
  ports are valid. A project's own parts go in its `parts/` folder ("Duplicate
  and edit" from the library).
- Robots: two wheels and a caster (differential drive), four driven wheels
  (skid steer, with slip in turns), servos (a gripper, a sensor turret).
- A 3D view of coloured blocks in the window: boxes, cylinders, spheres,
  tori, pyramids and cones, flat shading, an orbit camera, picking. A small renderer of our own, no game engine. The
  same editor places obstacles in the world (the world editor moved from
  v0.4).
- The simulation stays 2D (a flat floor, a lidar in a plane); the robot and
  the world are shown in 3D. A turret turns its sensor; a gripper picks up a
  light object between its jaws (a simple rule, not physics).
- Assembly checks are warnings with codes (a new KD12xx range); they never
  stop the robot.
- The mobile robot template becomes a robot built from real parts, so the
  first five minutes need no building.
- I/O boards (Arduino, ESP32) take part in the assembly and its checks; nodes
  run on the computer (VISION.md §8: no nodes on microcontrollers).

First library (draft, about 30 of the parts students buy most):

| Category › Type | Parts |
|---|---|
| Computers › Single-board computers | Raspberry Pi 4 Model B, Raspberry Pi 5 |
| Computers › Microcontroller boards | Arduino Uno R3, ESP32 DevKitC |
| Sensors › Distance sensors | HC-SR04 ultrasonic, VL53L0X time of flight, Sharp GP2Y0A21YK0F infrared |
| Sensors › Lidars | Slamtec RPLIDAR A1, LDRobot LD19 |
| Sensors › Accelerometers (IMU) | MPU-6050 IMU, BNO055 IMU |
| Sensors › Line sensors, Bumpers | Pololu QTR-8A line sensor array, microswitch bumper |
| Sensors › Cameras | Raspberry Pi Camera Module 3 (an image rendered from the 3D view, if time allows) |
| Motors › Gear motors | TT gear motor 1:48, N20 gear motor with encoder, JGA25-370 gear motor with encoder |
| Motors › Servos | SG90, MG996R |
| Drivers | L298N, TB6612FNG, PCA9685 (servos) |
| Power | 4×AA holder, 2×18650 holder, 2S LiPo 2200 mAh, LM2596 step-down converter |
| Mechanics | 2WD acrylic chassis kit, 4WD chassis kit, 65 mm wheel, ball caster |

First step of the milestone: a prototype of the 3D view, to measure its cost
before the rest is planned in detail.

**Done when**: without a terminal, in 10 minutes, a student builds from
nothing a two-wheel robot with a lidar and a Raspberry Pi that drives, and
an arm of three servos whose joints move in 3D; gets an explained warning
for a wrong assembly (a servo too weak, a current too high); codes the
first in `main.py` with `robot.lidar` and `robot.base`; and the simulated
robot behaves like its parts (top speed, lidar range and rate).

---

## v0.6 — ROS 2 interoperability

**Status: started, without a ROS 2 to try it on.** Step 1, ROS 2's wire
format, is done: the new crate `kodora-ros` (no network) knows ROS 2's
types as written in their `.msg` files, their type hash (`RIHS01_…`),
their bytes in CDR (fixed-size arrays included), rmw_zenoh's keys and
liveliness tokens, the attachment of every message, and converts
Kodora's standard messages to ROS 2's and back (`Twist`, `Vector3`,
`Pose`, `Float64`, `Odometry`, `LaserScan`, `Range`, `Imu`,
`JointState`, and the robot's transform on `/tf`). What is checked: the
hash of `std_msgs/String` and the keys and tokens against the examples
of rmw_zenoh's design document; the hashes of `Float32`, `Int32`,
`Range`, `Imu` and `rcl_interfaces/Log` against values published as
seen on a running ROS 2 Jazzy. What is not: a conversation with a
running ROS 2 node. The choice is a bridge in Kodora (its messages stay
simple, ROS 2's are made on the way), not Kodora nodes speaking
rmw_zenoh themselves.

Step 2, the bridge, is done: `ros: true` in robot.yaml (or `router:` and
`domain:`) makes `kd run` bridge the robot's topics to ROS 2's router
(docs/ros2.md). Tested with a stand-in for ROS 2's router and a Zenoh
session that speaks as rmw_zenoh does: `/odom` and `/tf` arrive in ROS
2's types with their attachment, the bridge is in ROS 2's graph as the
node `/kodora`, and `/cmd_vel` from ROS 2 reaches the robot.

Next: try it with ROS 2 Jazzy in WSL2 or Docker (`ros2 topic echo`,
RViz), then the Nav2 example; the robot's sensors on servos on `/tf`;
services; Humble's `Range`. Solved: with `ros:` and `kd run --network`
on the same computer as ROS 2's router, Kodora's router leaves port 7447
to it, even when it starts first.

- Exchange topics and services with ROS 2 nodes (Humble, Jazzy, Kilted).
- Mapping between Kodora messages and standard ROS 2 types
  (`geometry_msgs`, `sensor_msgs`, `nav_msgs`).
- Decide between a bridge and wire compatibility with `rmw_zenoh` (see
  VISION.md §7).
- Example: a Kodora robot in the simulator driven by ROS 2 Nav2 (running in
  Docker or WSL2).
- QoS: map Kodora's behavior to ROS 2 QoS profiles, with explicit warnings
  when settings conflict (moved from v0.3).

Research notes (December 2026):

- `rmw_zenoh` is Tier 1 since Kilted. Its maintainers promise wire
  compatibility from Kilted on; Jazzy had a breaking change; Humble is not
  tested by the maintainers.
- Keys: `<domain>/<full name>/<DDS type>/RIHS01_<hash>`, for example
  `0/chatter/std_msgs::msg::dds_::String_/RIHS01_…`. Services use the same
  form, as queryables.
- Presence: `@ros2_lv/<domain>/<zid>/<node>/<entity>/<NN|MP|MS|SS|SC>/<enclave>/<namespace>/<node>/<topic>/<type>/<hash>/<qos>`.
- Attachment of every message: sequence number (8 bytes), timestamp
  (8 bytes), then the 16-byte GID preceded by its length (1 byte).
- A router is required: `rmw_zenohd`, on port **7447**, the same as
  `kd run --network`: solved, Kodora leaves it to ROS 2 (`ros:`). Sessions are in peer mode.
- Kodora's standard messages differ from ROS: `Pose` uses roll, pitch, yaw
  instead of a quaternion; `LaserScan` has no header. Types need a mapping,
  even with wire compatibility.
- Zenoh version: Kilted cites 1.0.4, Kodora uses 1.10. Compatibility between
  1.x versions is to be checked.

**Done when**: the Nav2 example works from a Kodora project, documented step
by step.

---

## v0.7 — Real hardware

- Linux ARM (Raspberry Pi) wheels and installer.
- Drivers for the parts of the library: motors (PWM, serial), the common USB
  lidars, IMUs, a camera. The same `robot.yaml` (its `parts:`) runs in
  simulation or on the robot: `kodora run --target sim` / `--target robot`.
- Coordinate frames and transforms (a simple, explicit alternative to TF),
  taken from the parts' positions.
- Run nodes of a PC on a robot of the network (`kd run --join rover`), for
  heavy computations (moved from v0.3).

**Done when**: the robot built in v0.5 runs unchanged on a real Raspberry Pi
robot made of the same parts.

---

## Later (unordered, re-evaluated after v0.7)

- Block programming inside a node (in the spirit of Scratch, based on
  Blockly), generating readable Python that can be opened and edited (moved
  from v0.5; the node editor itself is in v0.4). The blocks live in the same
  node editor as the graph: a node written in blocks opens (Tab) to
  show its blocks, with the same zoom, wires and fields.
- More of Blender's node editor tools in the graph: box select
  (Shift+drag), the knife that cuts wires (Ctrl+right drag), frames that
  group nodes.
- More robots in the builder: mecanum and omni wheels, arms.
- Electrical problems visible in the simulation (a battery that runs down, a
  board that resets), beyond the v0.5 warnings.
- Wire-by-wire wiring diagrams of an assembly.
- A separate, community-maintained parts repository, updated without a new
  Kodora release.
- macOS support in CI and installers.
- Recording and replay (bag-like), with playback in the debug window.
- An access key for robots visible on the network (`kd run --network`).
- Bridge to a 3D simulator (Gazebo, Webots or MuJoCo), for arms, drones and
  uneven ground.
- Node lifecycle (managed start/stop), for teams that need it.
- Rust user API polished and documented, including messages as Rust
  structs.
- Several robots in one simulation.
- Teaching material: a free course built on Kodora.
- Toward 1.0 for SMEs: API stability guarantees, long-term support releases,
  performance benchmarks, security review.
- Microcontrollers through Zenoh-pico.
