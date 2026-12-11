# Kodora — Vision

> **Robotics made simple.** From a fresh laptop to a moving robot in five minutes,
> on Windows, macOS and Linux. Build your robot from real parts, code it in
> Python (later with visual blocks); grow into Rust and ROS 2 when you need to.

Status: draft v0.2 — December 2026. License: Apache-2.0.

---

## 1. The problem

ROS 2 is the de facto standard of robotics software, and its ecosystem (Nav2,
MoveIt, hundreds of drivers) is irreplaceable. But getting started with it is
painful, and the pain does not stop after the first week:

- **Installation**: tied to a specific Ubuntu version, second-class on Windows,
  workspaces that must be `source`d in every terminal.
- **Build system**: colcon, ament, CMake, `package.xml`, `setup.py`;
  dependencies declared twice.
- **Concepts up front**: QoS, executors, lifecycle, launch, TF must be
  understood before anything works.
- **Silent failures**: incompatible QoS settings break communication with no
  clear error.
- **Networking**: DDS discovery is heavy and unreliable, especially on Wi-Fi.
- **Messages**: defined in `.msg` files that must be compiled.
- **Launch files**: three formats (XML, YAML, Python), no clear standard.
- **Tooling**: cryptic errors, scattered debugging tools, fragmented and
  outdated documentation.

The result: students spend their first weeks fighting the tooling instead of
building robots, and many give up.

## 2. Who it is for

| Priority | Users | What they need |
|---|---|---|
| **1 — now** | Engineering and university students, teachers | Works in 5 minutes on their own laptop (usually Windows). Python. Clear errors. A simulator, no hardware required. |
| 2 — next | Makers, hobbyists, robotics clubs | Same code in simulation and on a Raspberry Pi. |
| 3 — later | Beginners (high school, outreach) | Visual programming: node graph + blocks. |
| 4 — when mature | SMEs and integrators | Stability, long-term support, ROS 2 interoperability, performance. |

**Guiding principle — low floor, no ceiling**: a beginner starts with blocks
or 10 lines of Python; an expert can drop down to Rust, tune transport
settings, or plug into ROS 2. Nobody hits a wall.

### First concrete use case

1. A **differential-drive mobile robot with a lidar** in a built-in 2D
   simulator, teleoperated from the keyboard, visible in its window.
2. The **same node code** running on a **Raspberry Pi** with real sensors and
   motors.

## 3. The first five minutes (the experience we design for)

```console
> uv tool install kodora        # or a one-line PowerShell installer
> kodora new my_robot          # `kd` is a short alias: kd new my_robot
> cd my_robot
> kd run
  ✓ sim       started   (2D world: "warehouse")
  ✓ teleop    started   (use arrow keys)
  ✓ lidar     publishing /scan at 10 Hz
  → Open http://localhost:7447 to see your robot
```

A Python node looks like this:

```python
from kodora import Node, msg

@msg
class Twist:
    linear: float
    angular: float

node = Node("avoider")
cmd = node.publisher("/cmd_vel", Twist)

@node.subscribe("/scan")
def on_scan(scan: msg.LaserScan):
    if min(scan.ranges) < 0.3:
        cmd.publish(Twist(linear=0.0, angular=1.0))
    else:
        cmd.publish(Twist(linear=0.5, angular=0.0))

node.spin()
```

No build step, no `.msg` file, no sourcing, no QoS to choose.

## 4. Build your robot from real parts

Writing nodes is half of robotics; the other half is choosing the hardware.
Today these are separate worlds. Tinkercad simulates Arduino circuits, not
robots. Gazebo and Webots simulate robots, but describing one takes hours of
URDF or XML. LEGO and VEX are closed ecosystems. Nothing links "I choose my
parts" to "my software is ready". Kodora links them (v0.5):

- **A library of real parts**, sorted by category, with industry references:
  boards, sensors, motors, drivers, batteries, wheels, chassis. Each part is
  one open file: its specifications with units and sources, its shape, its
  ports, an indicative price.
- **A simplified digital twin.** The robot is built from coloured blocks in a
  3D view, with only what matters to its code: sizes and positions, the range,
  rate and noise of its sensors, the speed and encoders of its motors, its
  mass. Not a CAD tool.
- **Choosing the hardware gives the software.** A part brings its simulated
  model, its topics and its nodes: an RPLIDAR A1 on the chassis gives `/scan`
  with its real range and rate; two motors and a driver give `/cmd_vel` with
  the real top speed. The same `robot.yaml` runs on the real robot later
  (v0.7).
- **Checks, not electrical simulation.** Kodora explains voltage, pin,
  current and battery problems; the robot still runs.
- **One robot, many nodes.** The robot is the top-level object: its parts,
  its nodes and the wires between them. An optional `main.py` gets a `robot`
  object with one handle per part (`robot.lidar`, `robot.base`), so a beginner
  codes the whole robot in one file. It is a normal node, and messages never
  go through it: growing up means splitting it into several nodes, not
  learning another system.
- **A shopping list** of the robot, to build the real one.

The data is the hard part. We start with about 30 parts that students
actually buy, every value sourced and checked by the CI, and grow the library
with contributions. Shapes are our own blocks: no manufacturer 3D models or
photos.

## 5. Design principles

1. **Five minutes to the first robot.** Measured on a fresh Windows machine.
   Any change that makes this slower is a regression.
2. **Low floor, no ceiling.** Simple by default; every advanced concept stays
   reachable, but is never required up front.
3. **One tool.** A single `kodora` command (short alias: `kd`): `new`, `run`,
   `add`, `doctor`, `topic`, … No separate build system, no environment to
   source.
4. **The code is the schema.** Messages are Python dataclasses or Rust
   structs. No IDL, no code generation step for the user.
5. **Good defaults, explicit escape hatches.** QoS is negotiated
   automatically; it can be overridden when needed.
6. **Errors explain and suggest a fix.** Every error says what happened, why,
   and what to do next, in plain language. No silent failures: if two nodes
   cannot talk, Kodora says so.
7. **Windows is a first-class platform.** Tested on every commit, not ported
   afterwards.
8. **Interoperate, don't reimplement.** We will never rewrite Nav2 or MoveIt.
   We talk to ROS 2 instead.
9. **Rust inside, Python (and blocks) outside.** The core, the CLI and the
   simulator are written in Rust for robustness and performance. Users never
   have to touch Rust.
10. **One declarative file.** `robot.yaml` describes what the robot is made
    of and what runs, with which parameters, on which machine. It is also what
    the window's editors (graph, robot builder) edit.

## 6. Landscape and differentiation

| | What it is | Strength | Gap for our users |
|---|---|---|---|
| **ROS 2** | Full robotics framework | Huge ecosystem, industry standard | All the problems in §1 |
| **Zenoh** | Pub/sub/query protocol (Rust) | Light, efficient, works well over Wi-Fi | A transport, not a framework: no nodes, launch, tooling, simulator |
| **rmw_zenoh** | Zenoh as a ROS 2 middleware (Tier 1 since Kilted; Fast DDS stays the default) | Fixes ROS 2 networking | Fixes networking only; the rest of ROS 2 stays the same |
| **Hiroz** (ZettaScale, experimental) | Zenoh-native, ROS 2-compatible stack in Rust (Python, Go bindings) | Talks to ROS 2 nodes without any ROS install | Targets ROS developers; no learning-focused tooling, simulator or visual programming |
| **dora-rs** | Dataflow framework in Rust (1.0), Python/Rust/C++ nodes, YAML graphs | Closest to our vision, fast | Focused on AI/dataflow pipelines; Windows is supported but not the primary platform; no built-in learning path or visual programming |
| **copper-rs** | Deterministic Rust runtime, graph fixed at compile time (stable since 2026) | Real-time, replay, embedded | Rust only, aimed at experts |

**Our bet: developer experience and learning, not transport.** Zenoh is a good
technical choice but no longer a differentiator on its own (ROS 2 already
offers it). Kodora differentiates on:

- **Installation and onboarding**: one command, five minutes, Windows first.
- **A single CLI** with `doctor` and readable errors.
- **Built-in 2D simulator and debug window** (a native application, not the
  browser), no extra install.
- **Build your robot from real parts** (§4): a library of real components and
  a simplified 3D digital twin, where choosing the hardware gives the
  software.
- **Visual programming**: a node graph (like Blender's node editor) where each
  node's behaviour can be written in blocks (like Scratch), generating Python.
- **ROS 2 interoperability**, so learners and teams keep access to Nav2,
  MoveIt and drivers.

## 7. Technical direction (provisional)

- **Core, CLI, simulator**: Rust.
- **User API**: Python first (PyO3 + maturin), Rust API available.
- **Transport**: Zenoh.
- **ROS 2 interoperability**: first via a bridge; we will evaluate being
  wire-compatible with `rmw_zenoh` (same key expressions and encoding, the
  approach Hiroz takes), which would remove the need for a bridge.
- **Python tooling**: uv.
- **Code and documentation**: English.
- **Quality level**: fast prototype, with two non-negotiables from day one:
  tests for every feature and CI on Windows and Linux.

## 8. Out of scope (for now)

- Hard real-time guarantees and deterministic scheduling (copper-rs's domain).
- Safety certification (ISO 13849, IEC 61508, ISO 26262).
- Nodes on microcontrollers (ESP32, STM32). In the robot builder they are I/O
  boards of the assembly; nodes run on a computer. Zenoh-pico may change this
  later.
- Reimplementing Nav2, MoveIt or ROS drivers.
- Our own 3D physics engine. The simulation stays 2D (a flat floor, a lidar
  in a plane); from v0.5, robots and worlds are *shown* in 3D. For arms,
  drones or uneven ground we bridge to existing 3D simulators (Gazebo, Webots,
  MuJoCo).
- Electrical simulation and CAD. The robot builder checks compatibility and
  draws simple blocks.
- Our own transport protocol.
- Full feature parity with ROS 2.

## 9. Risks (honest list)

| Risk | Mitigation |
|---|---|
| **Single maintainer** — burnout, bus factor of one | Small scope, automated tests and CI, good docs so others can contribute |
| **Scope creep** — "everything ROS 2 does" | This document's out-of-scope list; every new feature must serve the first-five-minutes experience or the first use case |
| **Rust learning curve** for the maintainer | Rust code is explained as it is written; keep the core small and idiomatic |
| **dora-rs or Hiroz move into our space** | Stay focused on learners and DX; interoperate rather than compete where possible |
| **Dependence on Zenoh** | Hide it behind a small internal transport interface |
| **The parts library** — thousands of datasheets to enter, check and keep up to date | Start with about 30 common parts; one open file per part, every value sourced and checked by the CI; contributions; a project can add its own parts |
| **The 3D view** — a large piece of work for a maintainer learning Rust | Coloured blocks only (boxes, cylinders), no game engine; a prototype first to measure the cost; physics stays 2D |

## 10. How we measure success

- Time from a fresh Windows install to a moving simulated robot: **< 5 min**.
- Number of concepts a user must learn before their first working node: **≤ 3**
  (node, topic, message).
- Every error message seen in user testing has a suggested fix.
- Later: adoption in at least one course or student robotics club.
