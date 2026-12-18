# CLAUDE.md — Kodora

Guidance for Claude (and any contributor) working on this repository.
Full context: [VISION.md](VISION.md) and [ROADMAP.md](ROADMAP.md).

## What Kodora is

An open-source, simpler alternative to ROS 2: from a fresh laptop to a moving
robot in five minutes, Windows first. Rust core, CLI and simulator; users
write Python (later also visual blocks). Zenoh transport. ROS 2
interoperability instead of reimplementing its ecosystem. The robot is
built from a library of real parts (v0.5); next: talk to ROS 2 (ROADMAP
v0.6). License Apache-2.0.

Primary users right now: students. Every change is judged against one
question: **does it keep the first five minutes simple?**

## Architecture

```
crates/kodora-core   Rust library: schema.rs (message types, fingerprint),
                     codec.rs (CDR encoding), node.rs (Router, Node, Publisher,
                     Subscriber, Inbox over Zenoh), msgs.rs (standard messages),
                     graph.rs (nodes describe themselves; Graph follows them),
                     signature.rs (a type from its signature), text.rs (values
                     as YAML), service.rs, param.rs, data.rs (data offered on
                     request), lifecycle.rs (stop and restart requests,
                     shutdown), log.rs, diagnose.rs (KD11xx warnings),
                     discovery.rs (robots of the network), names.rs, meta.rs,
                     error.rs
crates/kodora-sim    2D simulator, pure library (no network): world.rs (YAML
                     and PNG worlds), sim.rs (kinematics, collisions,
                     odometry from encoders), lidar.rs (several, each where
                     it is mounted), geometry.rs (the robot's outline: a
                     disc or a convex polygon), look.rs (the robot's blocks
                     of six forms, each with its own axes, and its topics,
                     for the window), servo.rs (servos turned at their
                     speed, the parts on them posed), rng.rs
crates/kodora-parts  The parts library, pure library (no network): part.rs
                     (a part: kind, specifications with unit and source,
                     ports, shape; its rules), library.rs (built-in parts
                     and a project's own), assembly.rs (robot.yaml's
                     `parts:`, parts on parts → the simulator's robot,
                     its drive found, its look, a node per part),
                     checks.rs (KD1250-1262: what would go wrong with
                     the real robot, its budget, its shopping list),
                     joint.rs (`joint:` and `link:`, the eleven joints
                     of ISO 3952) + mechanism.rs (the parts moved by
                     their joints, loops closed by a solver, mobility),
                     shape.rs (basic shapes and their materials),
                     build.rs (builds `parts/` into the program)
crates/kodora-ros    ROS 2 without ROS 2, pure library (no network):
                     interface.rs (ROS 2 types as in their .msg files),
                     hash.rs (their type hash, RIHS01), cdr.rs (ROS 2
                     messages in CDR, fixed-size arrays), keys.rs
                     (rmw_zenoh's keys and liveliness tokens),
                     attachment.rs (rmw_zenoh's attachment), convert.rs
                     (Kodora's standard messages as ROS 2's, and back)
crates/kodora-project Robot projects, shared by the CLI and the window:
                     config.rs (robot.yaml), new.rs (+ templates/), edit.rs
                     (changes to robot.yaml that keep its comments),
                     running.rs (.kodora/run.json: the robot running in a
                     project), recent.rs + places.rs (recent projects,
                     settings and Documents folders), children.rs (processes
                     that end with their parent, no console window),
                     python.rs (the Python where Kodora is installed),
                     check.rs (syntax of a project's files, for the Code
                     tab), catalog.rs (the ready-made nodes, `use:`),
                     plan.rs + scan.py (the graph before the robot runs),
                     error.rs (errors with a code and a fix)
crates/kodora-view   The window (egui/eframe): app.rs (home screen or project,
                     screenshots), home.rs (new project, open, recent ones),
                     project.rs (Start/Stop/Restart bar, changed files),
                     runner.rs (`kd run` started by the app, its output),
                     view.rs (the tabs, keyboard), link.rs (connection),
                     robot.rs (the simulated robot, in 2D or 3D) +
                     scene3d.rs (blocks in 3D), build_tab.rs (the
                     Build tab: the parts library, the robot in 3D, a
                     part dragged onto the robot, selected, its keys) +
                     placing.rs (where a part dropped goes: on the face
                     under the pointer, turned to it) + posing.rs (a
                     joint moved by the pointer) +
                     build_card.rs (the card of the part selected) +
                     parts_edit.rs (parts removed, turned, copied and
                     mirrored with the parts on them),
                     graph_tab.rs (the node editor) + canvas.rs
                     (zoom and move) + node_card.rs (a node's card, its
                     fields) + wires.rs (where the wires go) +
                     value_line.rs (a message in one line) +
                     layout.rs + panel.rs (side panel: services, code) +
                     graph_edit.rs (robot.yaml's graph, changed with the
                     mouse, undo, .kodora/graph.json), code_tab.rs +
                     code_files.rs + highlight.rs (the editor: files,
                     saving, editing keys, colors), topics_tab.rs +
                     watch.rs (rates), logs_tab.rs
crates/kodora-cli    `kodora` / `kd` command: run.rs (+ interrupt.rs),
                     sim_node.rs (simulator thread of `kd run`),
                     ros_bridge.rs (the bridge to ROS 2, `ros:`), app.rs
                     (`kd app`), view.rs (`kd view`), live.rs (finding the
                     running robot, `--robot`), control.rs (`kd stop`,
                     `kd restart`), nodes.rs, topic.rs, service.rs,
                     param.rs, robots.rs, catalog.rs, parts.rs (the `kd`
                     commands of the same names), diagnose.rs, doctor.rs
crates/kodora-py     PyO3 extension `kodora._core` (links kodora-cli, so the
                     Python package ships the CLI)
python/kodora        User-facing Python API: @msg (_msg.py), Node (_node.py:
                     topics, timers, services, parameters), Robot
                     (_robot.py: a node with one handle per part),
                     standard messages (msgs.py), exceptions (_errors.py),
                     nodes/ (the ready-made nodes and their cards,
                     catalog.yaml)
tests/python         pytest: API tests, and end to end `kd new`, `kd run`, the
                     commands, the window and the app (screenshots), and the
                     network
docs/tutorial.md     Step-by-step tutorial; its outputs come from real runs:
                     update it when a command, an output or the API changes
parts/               The parts library: one YAML file per real part, every
                     value with its unit and source (see parts/README.md)
installer/           Windows installer (Inno Setup, kodora.iss), built and
                     tried by the CI (wheels.yml); see installer/README.md
```

Key decisions:

- `kd run` starts a Zenoh **router on 127.0.0.1 only**; nodes connect as
  clients through `KODORA_ENDPOINT`. No multicast, no firewall prompt.
  `--network` (or `network: true` in robot.yaml) opts in: the router listens
  on every interface (port 7447 when free) and answers multicast discovery
  (`kd robots`, `--robot NAME|ADDRESS`, core `discovery.rs`). Routers never
  connect to each other, so robots on the same network stay separate.
- Every publication carries metadata (schema fingerprint, publisher node,
  signature) so subscribers report type mismatches instead of failing silently.
- Messages are encoded in little-endian **CDR** (ROS 2 wire format).
- Errors carry stable codes: KD01xx schema, KD02xx codec, KD03xx names and
  connection, KD04xx type checks, KD05xx robot.yaml, KD06xx `kd new`,
  KD07xx `kd run` and `kd view`, KD08xx simulator and worlds, KD09xx
  services and parameters, KD10xx network, KD11xx diagnosis warnings,
  KD12xx parts and assembly, KD13xx ROS 2. Never reuse a code for a
  different error.
- Standard messages are defined twice, identically: in Rust (msgs.rs, the
  simulator publishes them) and in Python (msgs.py). A test checks that their
  fingerprints are equal.
- With a `simulator:` section, `kd run` runs the simulator in a thread
  (physics at 50 Hz, real time). For every project it starts the window as a
  separate process (`python -m kodora view`), so a display problem never
  stops the robot. Closing the window stops everything; `--headless` skips
  it. The window needs only the router address: nodes describe themselves,
  the simulator serves its world on `kd/@sim/world`, and `kd run` publishes
  the nodes' output on `kd/@log`. Keyboard commands go to `/cmd_vel/teleop`
  and take priority over `/cmd_vel`.
- `node.spin()` handles timers and messages one at a time on the Python
  thread; waits release the GIL and return every 100 ms so Ctrl+C works.
  It also returns when `kd run` publishes `kd/@shutdown` (stop or restart):
  nodes end normally even where Ctrl+C does not reach them (Windows without
  a console), and are killed after a grace period otherwise.
- `kd run` answers `kd/@run/stop` and `kd/@run/restart` (`kd stop`,
  `kd restart`, later the app's buttons). A restart reads robot.yaml again
  (refused if it has an error) and restarts the nodes and the simulator on
  the same router, so the window and the tools stay connected. Processes
  started without a console get `CREATE_NO_WINDOW` on Windows
  (`kodora-project/src/children.rs`).
- Internal Zenoh keys start with `kd/@` (a `@` segment is never matched by
  `kd/**`, so they never mix with topics): `kd/@node/<name>/<id>` (liveliness:
  the node runs), `kd/@info/<name>/<id>` (its description, JSON),
  `kd/@param/<name>/<id>`, `kd/@srv/<service>`, `kd/@log` and `kd/@logs`
  (output of the nodes, published by `kd run`), `kd/@robot` (`kd run`'s
  RobotInfo), `kd/@sim/world`, `kd/@run/stop` and `kd/@run/restart`
  (requests to `kd run`), `kd/@shutdown` (nodes must end). Descriptions in
  JSON tolerate unknown and missing fields, so tools and nodes of different
  versions get along.
- The app (`kd app`, and `kodora-app`, a Python gui-script: no console on
  Windows) never runs nodes itself: ▶ Start runs `python -m kodora run
  --headless` with the Python where Kodora is installed (`KODORA_PYTHON`,
  set by the package), finds its router in `.kodora/run.json` (matched by
  `KODORA_RUN_ID`) and shows its output in the Logs tab. ■ Stop and
  ↻ Restart are the requests of `kd stop` and `kd restart`, so the window
  of `kd run` has the same buttons. Closing the app stops its robot.
- The Code tab edits the project's files in the window (no external
  editor needed). Saving checks the syntax: Python files are compiled, not
  run, by the Python where Kodora is installed; robot.yaml and the worlds
  are read as `kd run` reads them (`kodora-project/src/check.rs`). ▶ Start
  and ↻ Restart save the files first; leaving with unsaved changes asks.
  Files keep their line endings (CRLF) and byte order mark. Colors come
  from small hand-written scanners (no dependency).
- Ready-made nodes: `use: avoid` in robot.yaml runs `python -m
  kodora.nodes.avoid` (exclusive with `run:`). Their cards
  (`python/kodora/nodes/catalog.yaml`: topics, parameters with default,
  unit and range) and their code are built into the program
  (`include_str!`); a test checks that each running node describes itself
  as its card says. `kd catalog NAME --copy` (and the window's "Copy into
  my project") writes the code into `nodes/` and switches the node to
  `run:`. Before the robot runs, the graph comes from robot.yaml, the
  cards, the scripts read by Python's `ast` without running them
  (`plan.rs`, `scan.py`) and the simulator's fixed description.
- Parts (v0.5): one YAML file per real part in `parts/`, built into the
  program (`kodora-parts/build.rs` writes the list of `include_str!`).
  Every value has a unit (one fixed unit per specification, `SPECS`) and a
  source, or is marked `estimated`; `checked: false` until a person has
  compared the values with the datasheet, and the tools say so. A test
  checks every file. A project's own `parts/` folder adds parts or replaces
  the library's (same `id`). Shapes are our own coloured blocks (box,
  cylinder, sphere, torus, pyramid, cone), never a maker's 3D model. A
  part's `category` has two levels, a category (`CATEGORIES`) and a
  generic type in the plural, the word a student looks for (`[Sensors,
  Lidars]`); its file is in the folder of its category.
- A robot made of parts (`parts:` in robot.yaml, `kodora-parts/src/
  assembly.rs`, format in parts/README.md): the first part is the reference,
  as the fixed part of a CAD assembly; every other part is fixed `on:`
  another (the reference by default), `at:` a point from that part's top or
  one of its mounts, `turn:` in degrees (x, then y, then z). On a motor or a
  servo is on its output (a wheel on the shaft, an arm on the horn): it
  turns with it, a revolute joint not written. `joint:` makes a part
  move on the part it is on: one of the eleven joints of kinematic
  diagrams (ISO 3952, `kodora-parts/src/joint.rs`), its axis one of the
  part's, at its own `at:`, with a range and a start for each motion;
  the parts on it move with it (`mechanism.rs`: holder · pivot · motion
  · pivot⁻¹ · placement). `Placed.rest` is where `at:` and `turn:` put a
  part, before its joint moves it: copies, mirror images and moves are
  placed from it. `link:` joins a part to another than the one it is on
  (a frame on that part, the same frame on the part linked where it is
  with every joint at 0): it closes a loop, kept closed by damped least
  squares (central differences, lengths in tenths of a meter), the
  joints with a written `start:` held and reached step by step from 0;
  else every joint moves, else the loop stays open, in `notes`. Each
  link gives the equations its joint does not let move (six less its
  motions); the rank of their derivatives gives the mobility and the
  degree of hyperstatism (`Assembly.mobility`). Copies keep links inside
  them, mirror images none; removing a part removes the links to it.
  Basic shapes (`shape: box` and its sizes, `material:` that
  gives the mass, `kodora-parts/src/shape.rs`) stand beside the parts. The
  drive is found, not written: wheels on motors that touch the floor, axles
  across the robot, on both sides; the robot's frame is on the floor under
  their middle. Why wheels do not drive, or a lidar leans, goes to the
  assembly's `notes`, not to errors, so every step of a robot being built
  stays valid. The simulator follows the hardware. The outline holds every
  part; the top speed comes from the battery less the driver's drop (a
  motor's `power:`, then the driver's), the motors' no-load speed and the
  wheels (`kd run` explains it); each lidar scans from where it is, at its
  own rate; no encoders, no `/odom`. The simulation stays kinematic: mass
  and forces are not simulated. `kd run`'s simulator thread then makes one
  node per part that talks, named as in robot.yaml (the reference, when the
  robot drives: `/cmd_vel`, `/odom`; `lidar`: `/scan`), renamed with
  `topics:`, and keeps `/sim/pose`, `/sim/reset`, `/cmd_vel/teleop` and
  `kd/@sim/world` in the hidden node `_sim`. `SimInfo` carries the robot's
  blocks and the topics of its lidars and odometry, so the window draws the
  parts and follows renamed topics. A project without `parts:` keeps the
  disc robot and the `sim` node.
- The checks (`kodora-parts/src/checks.rs`, KD1250 to KD1262) are
  warnings, never errors: the simulated robot always runs. They read
  `power:` (voltage through regulators and drivers, less a driver's drop),
  `port:` (`<board>.<usb|uart|i2c|gpio|csi>`: a board's ports, I²C
  addresses, logic levels) and the parts' specifications; currents are
  estimates (a motor at a quarter of the way from no-load to stall), a
  servo's torque the worst case (its arm stretched out, held under half
  of its stall torque). `kd parts --check`, `kd run` and the Build tab
  show the same `Warning`s; `Assembly::budget` (mass, price, battery
  life) and `shopping_list` (`csv`) come from the same parts.
- `Robot()` (`python/kodora/_robot.py`) is a node (named `main` unless
  robot.yaml names it) with one handle per part of robot.yaml:
  `robot.lidar.closest(60)`, `robot.base.drive(0.2, 0.5)`,
  `robot.base.pose`. The parts come from `_core.robot_parts(folder)`
  (`Assembly::handles`: each part's kind and its topics, renamed by
  robot.yaml); a handle subscribes or publishes when first used, and
  messages go straight from the parts' nodes to it. A part asked what it
  cannot do raises `PartError` (KD1212) naming the part that can; an
  unknown part KD1213, a robot without parts KD1211. Before the robot
  runs, `scan.py` reads `robot.<part>.<member>` and the plan gives the
  node the topics of the parts it uses (`plan::member_topic`; keep it in
  step with `_robot.py`), with a note for a part that cannot. Parts that
  read the same topic share one subscriber (the servos' `/joint_states`).
  The mobile-robot template is a car of real parts with `main.py`; the
  robot-arm template three servos (`robot.shoulder.angle = 45`); the empty
  template has no parts (the Build tab starts from nothing; a round robot
  stands in meanwhile).
- Servos (`kodora-sim/src/servo.rs`): a part on a servo's output turns
  with it (its implicit revolute joint, `start:` its angle as built). Each
  servo is a node listening to `/<servo>/angle` (`Float64`, radians, 0 in
  the middle of its travel); the simulator turns it at the speed of its
  `speed` specification (s/60°), clamped to its `travel`, says once when
  asked beyond, and publishes every servo on `/joint_states` (`JointState`)
  from `_sim`. A part is posed by the turnings of the servos that carry it,
  innermost first, each about its axis as built (product of exponentials:
  `Servos::pose`); `RobotLook` carries the servos and which ones move each
  block, so the window poses the robot from `/joint_states`, and a lidar on
  a servo (a turret) scans from where it is turned. A servo in a closed
  loop is not turned (a note). Kinematic only: no gravity, no torque, no
  collisions between parts. A robot that does not drive is `still` in its
  topics: the window shows it up close, with its servos' angles, without
  the keys that drive. Python handles take degrees; the wire, radians.
- Sensors: a distance sensor is a lidar of five rays across its field of
  view (`SimConfig::rangers`, `LidarMount`), the closest hit published as
  `Range` on `/<sensor>/range` (`+inf`: nothing in range); an IMU
  publishes `Imu` on `/imu` from the robot's true motion (no drift, a
  little noise). Both are nodes named as their parts; the window draws
  the cones. Cameras, line sensors and bumpers publish nothing yet.
- The Graph tab is a node editor, used like Blender's but with a look of
  its own: a space zoomed and moved by hand (`canvas.rs`, not
  `egui::Scene`, whose text blurs), nodes as cards that fold (outputs on
  the right, parameter fields, inputs on the left, with rates and latest
  values), and a wire is a topic. Wires are drawn as in a control block
  diagram (`wires.rs`): lines at right angles that never cross a node,
  feedback loops in lanes of their own below the nodes (shorter loops
  inside longer ones) with the topic's name, and a dot where the wires of
  a topic part or meet. It changes robot.yaml
  (`kodora-view/src/graph_edit.rs`): "+ Node" (a ready-made node, or a
  new `nodes/<name>.py`), remove a node, parameters, and wires. A wire
  renames a topic of a node (`topics:`): the input follows the output,
  unless the input's node publishes that topic itself (then the output
  follows the input); the simulator (`sim`) is never renamed, a part is
  renamed in its `topics:` under `parts:`. Wires apply at the
  next start or restart; until then the graph shows robot.yaml ("changed"
  mode), with the rates of the topics that already run. A parameter
  changed while the robot runs is set in the node at once and saved in
  robot.yaml, without asking to restart. Blender's keys: Shift+A (or a
  right click) opens the Add menu under the mouse, a click selects
  (Shift+click: several, dragged together), X removes the nodes or the
  wire selected, H folds. Every change of robot.yaml made from the graph
  can be undone (Ctrl+Z, Ctrl+Shift+Z): a stack of robot.yaml's texts,
  refused once the file changed elsewhere; undoing a live parameter sets
  the old value in the node. Where the nodes are and which are folded is
  kept in `.kodora/graph.json` once the user moves or folds one.
- The Build tab (`kodora-view/src/build_tab.rs`, shown when the window has
  the project folder) builds the robot from robot.yaml as `kd run` does, and
  draws it in 3D with the library beside it: the basic shapes first, then
  its categories, their types with how many models each has (closed until
  clicked; a search opens the types it finds), then the models by their
  names. A part is dragged with egui's drag and drop; the robot is built
  again with it (drawn tinted) and, once dropped, a line is added to
  `parts:` (`Change::AddPart`, a key no node or part has). The first part
  dropped is the base (`base`); then a part goes `on:` the part under the
  pointer, against the face under it (`placing.rs`; the face is picked by
  ray, `scene3d::pick_hit`): turned to the face (on a top it stands, under
  a plate it hangs, against a side a sensor looks out and a motor's shaft
  comes out, any other part puts its bottom on it), its nearest point on
  the face, `at` on a grid of 5 mm along the face (1 mm, or as it is,
  where 5 would put it off the face). A motor goes on a free `motor_…`
  mount of the part under the pointer (on a top or under a bottom, its
  shaft outward), a wheel `on:` the motor under the pointer or the
  closest one without a wheel, and a motor's or a driver's only possible
  power source becomes its `power:`. A part selected is moved by dragging
  it (`Action::Grab`, then `Moved`: placed again with the parts on it,
  which are not under the pointer and leave their mounts free); a copy or
  a part moved keeps how it was turned on a face that faces the same
  way. A part selected with a joint is dragged to move its joint
  (`posing.rs`: its slide along its axis or on its plane, else its turn
  around its axis, within its range; Ctrl+drag moves the part), drawn
  with its axis in blue; robot.yaml's `start:` is written when it is let
  go; in a loop, the other joints follow. Links are dots (blue, orange
  where open); the status bar shows the mobility and, with loops, the
  hyperstatism. A click selects a part (orange
  edges) and opens its card on the right, always there so that the robot
  does not move on the screen: where it is and how it is turned (mm and
  degrees), its joint (type, axis, pivot, a slider per motion, limits),
  its link (the part, its type, axis and point, picked with a click on
  the robot), a shape's sizes, material and colour, its `power:` and `port:`,
  its warnings, its specifications with their sources; the robot follows a field while it
  is dragged, and robot.yaml is written when it is let go
  (`Change::SetPartField`, `RemovePartField`). X removes the part and the
  parts on it (`RemovePart`, those on it first), R turns it on its own z
  (Shift+R: 15°), Shift+D copies it with the parts on it, carried under
  the pointer until a click puts it down as a part of the library, M adds
  its mirror image across the reference's xz plane (`left` and `right`
  swapped in the names and mounts; a motor or a wheel turned half around
  to keep its shaft outward). The reference is not turned, copied or
  mirrored. Several changes made at once are undone in one step
  (`undo_mark`, `join_since`). Its changes share the graph's undo stack
  (`ProjectGraph`).
- The 3D view (Robot tab, 3D; the Build tab) is a small renderer of our
  own on egui's painter (`kodora-view/src/scene3d.rs`): boxes, cylinders,
  spheres, tori, pyramids and cones, each turned freely (a solid is a form
  on its own axes, `Place`), flat shading, faces turned away dropped and
  the others drawn from the farthest (no depth buffer; a line by its
  farther end), an orbit camera, picking by ray. Faces seen almost edge-on
  are drawn without egui's smoothing, which would turn their sharp corners
  into spikes. No game engine, no GPU code, no dependency. The simulation
  stays 2D: obstacles get a height only to be shown.
- When `kd run` starts a node, the name of robot.yaml wins over the one in
  the code (`KODORA_NODE_NAME`): the same code can run as two nodes.
- A project's environment uses the Python where Kodora is installed:
  `kd run` gives `KODORA_PYTHON` to `uv sync --python`. The project then
  takes the same Kodora wheel (a 32-bit Python first in the PATH would
  refuse a 64-bit one) and nothing more is downloaded.
- The Windows installer (`installer/kodora.iss`) is per user, without
  administrator rights: it bundles a pinned uv and the Kodora wheel, runs
  `uv tool install` with every uv folder (tools, Python) inside its own
  folder, adds `bin\` to the user's PATH and a Start menu shortcut to
  `kodora-app`. uv runs before Setup copies its files (`ssInstall`): if it
  fails, Setup shows why and stops with nothing installed. Inno Setup's
  RedirectionGuard is off: uv inherits it and could not use the junction
  it makes for Python (error 448). Projects find the wheel through
  `direct_url.json` (PEP 610) until Kodora is on PyPI.
- ROS 2 (v0.6, `ros:` in robot.yaml, `kodora-cli/src/ros_bridge.rs`,
  docs/ros2.md): a bridge, not Kodora nodes speaking ROS 2. A hidden node
  `_ros` follows the graph; every topic of a standard message with a ROS 2
  type (`kodora_ros::convert::MAPPINGS`, same name and fingerprint) that a
  Kodora node publishes goes to ROS 2, every one it listens to comes from
  ROS 2, through a Zenoh session (client) to rmw_zenoh's router
  (`rmw_zenohd`, 127.0.0.1:7447 by default), with rmw_zenoh's keys,
  attachment and liveliness tokens (the ROS 2 node `/kodora`). Its own
  messages never come back (`_ros` as publisher on Kodora's side, its GIDs
  on ROS 2's). `/odom` also gives `odom` → `base_link` on `/tf`, and the
  sensors' frames (their parts' names) are sent in `base_link` ten times a
  second. `/cmd_vel/teleop` and `/sim/…` stay Kodora's. Without ROS 2's
  router the robot runs and the bridge tries again every 3 s. With
  `--network`, Kodora's router leaves the port of ROS 2's router on this
  computer free (`Router::start_network_except`). Messages
  from ROS 2 are heard whatever their type hash (a wrong one is reported).
  Not yet tried with a running ROS 2.
- Tools (CLI commands, the window) connect as hidden nodes: names starting
  with `_` (`_run`, `_view`, `_kd_<command>_<pid>`) are left out of lists
  unless `--all`.

## Commands

```bash
cargo fmt --all                                    # format Rust
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace --exclude kodora-py         # Rust tests (kodora-py is tested via pytest)
uv sync                                            # build the Rust extension + install the package in .venv
uv run pytest                                      # Python tests
KODORA_TEST_WINDOW=1 uv run pytest                 # also open the real window (needs a screen)
uv run ruff check . && uv run ruff format --check .
uv run kd --help                                   # try the CLI
```

`uv sync` rebuilds the extension automatically when Rust files change
(`[tool.uv] cache-keys` in `pyproject.toml`). CI runs all of the above on
Windows and Linux (`.github/workflows/ci.yml`).

## Working rules

1. **One feature = tests + one commit.** No feature is done without tests.
   Commit messages follow Conventional Commits (`feat:`, `fix:`, `docs:`,
   `test:`, `refactor:`, `ci:`, `chore:`).
2. **CI must stay green on Windows and Linux.** Never assume a Unix
   environment: use `std::path`/`pathlib`, no shell-specific scripts in the
   core, no hard-coded `/` separators.
3. **Stay within the current milestone** of ROADMAP.md. Ideas for later go to
   the roadmap or an issue, not into the code.
4. **Errors are part of the product.** Every user-facing error says what
   happened, why, and how to fix it.
5. **No new dependency without a reason** stated in the commit message.
6. **The maintainer is learning Rust.** When writing or changing Rust code,
   prefer clear, idiomatic code over clever code, and explain non-obvious
   Rust (ownership, lifetimes, traits, async) in the conversation.
7. **Language**: code, comments, docs, commits and issues in English.
   Conversations with the maintainer in French.

## Code conventions

### Rust

- Edition 2024, stable toolchain, MSRV 1.95 (required by eframe).
- `cargo fmt` and `cargo clippy -D warnings` clean.
- Libraries: no `unwrap()`/`expect()` outside tests; errors with `thiserror`,
  `anyhow` only in the CLI binary.
- Public items have doc comments; examples in docs are tested (doctests).
- Unit tests next to the code (`#[cfg(test)]`), integration tests in
  `tests/`.

### Python

- Python 3.11+.
- Type hints on all public functions; `ruff` for lint and format; `pytest`
  for tests.
- The Python API must feel native: dataclasses, decorators, snake_case, no
  leaked Rust concepts.

## Out of scope (do not build)

Hard real-time, safety certification, nodes on microcontrollers,
reimplementing Nav2/MoveIt, our own 3D physics engine (the v0.5 robot builder
only *shows* the 2D simulation in 3D), electrical simulation, our own
transport protocol. See VISION.md §8.
