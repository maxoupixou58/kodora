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

Moved out: QoS negotiation to v0.4 (it matters with ROS 2); running the nodes
of a PC on a robot of the network (`kd run --join`) to v0.6, with real
hardware; an access key for robots visible on the network to "Later".

**Done when**: every common "why don't my nodes talk?" situation produces an
explicit message, and the debug window shows the whole running system.

---

## v0.4 — ROS 2 interoperability

- Exchange topics and services with ROS 2 nodes (Humble, Jazzy, Kilted).
- Mapping between Kodora messages and standard ROS 2 types
  (`geometry_msgs`, `sensor_msgs`, `nav_msgs`).
- Decide between a bridge and wire compatibility with `rmw_zenoh` (see
  VISION.md §6).
- Example: a Kodora robot in the 2D simulator driven by ROS 2 Nav2 (running
  in Docker or WSL2).
- QoS: map Kodora's behavior to ROS 2 QoS profiles, with explicit warnings
  when settings conflict (moved from v0.3).

**Done when**: the Nav2 example works from a Kodora project, documented step
by step.

---

## v0.5 — Visual programming

- Node editor in the debug window (in the spirit of Blender's node editor):
  create, connect and configure nodes; edits `robot.yaml`.
- Block programming inside a node (in the spirit of Scratch, based on
  Blockly), generating readable Python.
- Round trip: generated code can be opened and edited as Python.

**Done when**: a beginner builds an obstacle-avoiding robot without writing
any code, then opens the generated Python and understands it.

---

## v0.6 — Real hardware

- Linux ARM (Raspberry Pi) wheels and installer.
- Hardware nodes: motors (PWM/serial), a common USB lidar, IMU, camera.
- Same project runs in simulation or on the robot: `kodora run --target sim`
  / `--target robot`.
- Coordinate frames and transforms (a simple, explicit alternative to TF).
- Run nodes of a PC on a robot of the network (`kd run --join rover`), for
  heavy computations (moved from v0.3).

**Done when**: the v0.2 obstacle-avoidance node runs unchanged on a real
Raspberry Pi robot.

---

## Later (unordered, re-evaluated after v0.6)

- macOS support in CI and installers.
- Recording and replay (bag-like), with playback in the debug window.
- An access key for robots visible on the network (`kd run --network`).
- Bridge to a 3D simulator (Gazebo, Webots or MuJoCo).
- Node lifecycle (managed start/stop), for teams that need it.
- Rust user API polished and documented, including messages as Rust
  structs.
- Several robots in one simulation.
- Teaching material: a free course built on Kodora.
- Toward 1.0 for SMEs: API stability guarantees, long-term support releases,
  performance benchmarks, security review.
- Microcontrollers through Zenoh-pico.
