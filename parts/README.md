# The parts library

The real parts a Kodora robot is built from: one YAML file per part, built
into Kodora. `kd parts` lists them, `kd parts ID` shows one. A project can
add its own parts, or replace one of these, in its own `parts/` folder (a
file with the same `id` wins).

Every file is checked by a test (`cargo test -p kodora-parts`): a file that
breaks a rule below fails the CI, with a message that names the problem.

## A part

```yaml
id: rplidar-a1                    # the file's name; robot.yaml writes `part: rplidar-a1`
name: Slamtec RPLIDAR A1
category: [Sensors, Lidars]       # a category below, then a type (plural)
kind: lidar                       # what the simulator does with it
maker: Slamtec                    # optional
summary: A 360° laser scanner that turns about 5.5 times a second.
price: { value: 99, unit: EUR, estimated: true, note: indicative }
checked: false                    # true once a person compared every value with its source
sources:                          # the links the values come from
  product: https://www.slamtec.com/en/Lidar/A1
specs:
  range_max: { value: 12, unit: m, source: product, note: "6 m for A1M8-R4 and older" }
  supply_voltage: { min: 4.9, max: 5.5, unit: V, source: product }
  mass: { value: 0.17, unit: kg, estimated: true }
interface: { usb: 1 }             # what it needs of a board
shape:                            # coloured blocks, our own: no manufacturer models
  - box: { size: [0.0968, 0.0703, 0.03], at: [-0.012, 0, 0.015], color: dark }
  - cylinder: { radius: 0.035, height: 0.025, at: [0, 0, 0.0425], color: black }
```

## Rules

- **Every value has a unit and a source.** `source` names a link of
  `sources` (https only). A value that no source gives, or on which sources
  disagree, is marked `estimated: true`, with a `note` that says why.
- **One unit per specification**, so that values compare without
  conversions: `kd parts ID` and the list below (`SPECS` in
  `crates/kodora-parts/src/part.rs`) give each one. A value is `value: x`,
  or a range `min: a, max: b`.
- **Each kind gives what the simulator and the checks need**: a lidar its
  range, rate and samples; a motor its rated voltage, no-load speed and
  currents; a motor driver its voltage drop or on-resistance; a chassis its
  mounts. The test says what is missing.
- **`checked: false`** until a person has compared every value with the
  datasheet. The window and `kd parts` say so.
- Notes and summaries that contain `: ` or `, ` are written in quotes.

Categories: Computers, Sensors, Motors, Drivers, Power, Mechanics. The
second level is a generic type, the word a student looks for, in the
plural: `Lidars`, `Accelerometers (IMU)`, `Servos`, `Motor drivers`. The
window lists the types of each category, then the models of a type by
their names. Files are in the folder of their category.

Kinds: `computer`, `microcontroller`, `lidar`, `distance`, `imu`, `line`,
`bumper`, `camera`, `motor`, `servo`, `driver`, `servo_driver`, `battery`,
`regulator`, `chassis`, `wheel`, `caster`. (Basic shapes, kind `shape`,
have no file: robot.yaml gives them.)

## Shapes and positions

Meters; x forward, y to the left, z up. `at` is a block's center, from the
part's origin:

- most parts: the middle of their base (they stand on what holds them);
- motors: the center of the wheel on their shaft; the shaft points to +y,
  the body goes toward −y (a motor on the right side is turned around);
- servos: the middle of their base; their mount `output` is the top of
  the horn, where the parts they turn go;
- wheels: their center;
- casters: where the ball touches the floor.

Blocks are boxes (`size`), cylinders (`radius`, `height`), spheres
(`radius`), tori (`radius` to the middle of the tube, `tube`), pyramids
(`size`, the tip up) and cones (`radius`, `height`). A box or a pyramid can
turn around z (`yaw`, degrees); a cylinder, a torus or a cone stands up
(`axis: z`) or lies along `x` or `y` (a cone's tip toward the axis's end).
Colours: `green`, `blue`, `black`, `dark`, `gray`,
`silver`, `white`, `red`, `yellow`, `orange`, `purple`, `gold`, `clear`.

`mounts` are named points of a part where others go, from its origin:
`[x, y, z]`, or `{ at: [x, y, z], turn: 180 }` for a part placed there
turned (the right motor of a kit, its shaft outward). A chassis gives
`top` (where parts go), at least two `motor_…`, and `caster` if it has
one; a servo gives `output`.

## A robot made of parts

The `parts:` section of a project's robot.yaml builds the robot from these
parts. The simulator then follows them, and the graph shows a node for
each part that talks:

```yaml
name: rover
parts:
  base:        { part: chassis-2wd-acrylic }
  motor_left:  { part: jga25-370-encoder, at: motor_left, power: driver }
  motor_right: { part: jga25-370-encoder, at: motor_right, power: driver }
  wheel_left:  { part: wheel-65mm, on: motor_left }
  wheel_right: { part: wheel-65mm, on: motor_right }
  driver:      { part: l298n, at: [-0.06, 0, 0], power: battery }
  battery:     { part: holder-2x18650, at: [-0.02, 0.04, 0] }
  caster:      { part: ball-caster, at: caster }
  lidar:       { part: rplidar-a1, at: [0.04, 0, 0.05], topics: { scan: front/scan } }
simulator: { world: worlds/room.yaml }
nodes:
  avoid: { run: nodes/avoid.py, topics: { scan: front/scan } }
```

The Build tab of the window writes these lines: the first part dropped
is the base; then a part goes `on:` the part under the pointer, against
its face (a sensor on a side looks out of it, a part under a plate hangs
from it), a motor on a free mount of a kit, a wheel on the motor under
the pointer. It changes them too: a click on a part opens its card
(where it is, how it moves, its sizes, what powers it), a part selected
is dragged elsewhere (a part with a joint: dragged, its joint moves;
with Ctrl, the part itself), X removes it with the parts on it, R turns
it, Shift+D copies it and M adds its mirror image on the other side
(`motor_left` gives `motor_right`, at the kit's other mount).

- **The first part is the reference**, as the fixed part of an assembly
  in CAD: a chassis kit, a plate, the foot of an arm. It has no `on:`,
  `at:` or `turn:`.
- **Every other part is fixed `on:` another**: the reference when it
  says nothing. `at:` is in meters from the middle of that part's top,
  along its axes (x forward, y to the left, z up): `[x, y]` or
  `[x, y, z]`; or the name of one of its mounts (`at: caster`). `turn:`
  turns the part, in degrees: `turn: 90` around z, `turn: [90, 0, 0]`
  around x, then y, then z. Moving a part moves what is fixed on it.
- **On a motor or a servo is on its output**: a wheel `on: motor_left`
  is on its shaft, an arm `on: shoulder` on the servo's horn. It turns
  with it: a revolute joint, not written, within the servo's travel
  (`joint: { start: 45 }` says where it is).
- **Joints**: `joint:` says how a part moves on the part it is on, one
  of the eleven joints of kinematic diagrams (ISO 3952). It is fixed when
  nothing is said.

  | `joint:` | moves | |
  |---|---|---|
  | `fixed` | nothing | |
  | `revolute` | turn z | a hinge, an axle |
  | `prismatic` | slide z | a drawer, a slide |
  | `cylindrical` | turn z, slide z | a shaft in a bearing that slides |
  | `helical` | turn z (slide z = `pitch` a turn) | a screw |
  | `spherical` | turn x, y, z | a ball joint |
  | `universal` | turn x, y | a cardan joint |
  | `planar` | slide x, y, turn z | a part sliding on a table |
  | `sphere_cylinder` | slide z, turn x, y, z | a ball in a tube |
  | `cylinder_plane` | slide x, y, turn z, turn x | a roller on a plane |
  | `sphere_plane` | slide x, y, turn x, y, z | a ball on a plane |

  ```yaml
  lid:    { shape: box, size: [0.1, 0.08, 0.003], joint: { axis: y, at: [-0.05, 0, 0], start: -30 } }
  drawer: { shape: box, size: [0.08, 0.06, 0.02], at: [0, 0, -0.05], joint: { type: prismatic, axis: x, range: [0, 0.06], start: 0.02 } }
  ```

  The joint is where the part is placed, or at its own `at:` (meters, in
  the part's frame: a lid turns around its edge); its axis is the part's
  z, or `axis: x` or `y`. `type:` is `revolute` when not said (`joint:
  prismatic` alone says only the type). `range:` gives the limits of
  each motion, `[min, max]` in degrees for a turn and meters for a slide
  (±180° and ±5 cm when not said), one per motion when it has several;
  `start:` where each is (0 when not said); `pitch:` a screw's advance a
  turn (1 mm when not said). The parts on it move with it. Everything
  stays kinematic: no masses, no forces.
- **Closed loops**: `link:` joins a part to another than the one it is on,
  which closes a loop of parts: a four-bar linkage, a crank and its
  slider, a gripper.

  ```yaml
  plate:   { shape: box, size: [0.2, 0.15, 0.003] }
  crank:   { shape: box, size: [0.04, 0.01, 0.005], at: [-0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0], start: 30 } }
  coupler: { shape: box, size: [0.1, 0.01, 0.005], on: crank, at: [0.02, -0.05], turn: -90, joint: { at: [-0.05, 0, 0] }, link: { to: rocker, at: [0.02, 0, 0] } }
  rocker:  { shape: box, size: [0.04, 0.01, 0.005], at: [0.05, 0.02], turn: 90, joint: { at: [-0.02, 0, 0] } }
  ```

  `link: rocker`, or `{ to: rocker, at: [x, y, z], type: revolute, axis:
  z }`: the joint is on the part `to`, at `at:` from its anchor (as `at:`
  of a part on it), its axis one of that part's; `type:` is one of the
  eleven joints (`revolute` when not said). Place the parts assembled,
  every joint at 0: the point of the part linked that goes with the link
  is the one there then. The joints whose `start:` is written drive the
  loop and stay where they say; the others follow, kept on the same
  branch (a four-bar linkage does not cross). The window shows the
  robot's **mobility** `m` (the motions left free, wheels and servos
  included) and its **degree of hyperstatism** `h` (equations that repeat
  others: a planar four-bar linkage of revolute joints has `m = 1` and
  `h = 3`, since its axes must be parallel; a ball joint in place of one
  of them gives `h = 1`). They come from the rank `r` of the links'
  equations where the robot is: `m = motions − r`, `h = equations − r`.
- **Basic shapes**: `shape:` instead of `part:`, with its sizes in meters
  (`box` and `pyramid`: `size: [x, y, z]`; `cylinder` and `cone`:
  `radius`, `height`; `sphere`: `radius`; `torus`: `radius`, `tube`),
  its `material:` (`pla` when not said, `petg`, `abs`, `acrylic`,
  `aluminium`, `steel`, `wood`), which gives its mass (estimated, solid),
  and maybe a `color:`.

  ```yaml
  plate: { shape: box, size: [0.2, 0.15, 0.003], material: acrylic }
  arm:   { shape: box, size: [0.12, 0.02, 0.005], on: shoulder, at: [0.06, 0, 0] }
  ```
- **The drive is found, not written.** Wheels on motors drive when they
  touch the floor (the robot's lowest point), their axles across the
  robot, with wheels on both sides. Its top speed comes from the motors
  under the voltage they really get: the battery that powers their driver
  (`power:` of the motor, then of the driver), less what the driver
  loses; without `power:`, their rated voltage. The speed is the no-load
  one, so a real robot, loaded, goes a little slower. `kd run` explains
  the calculation, and says why wheels do not drive. A robot without a
  drive stays where it is: an arm on a table.
- **The simulator follows the hardware.** The robot turns around the
  middle of its driving wheels. Its outline (for collisions) holds all of
  its parts. Casters reach the floor; spacers are drawn above them. Each
  lidar scans from where it is, with its range, rate, number of rays and
  noise. Motors without encoders give no odometry: no `/odom`.
- **Topics.** A lidar publishes `/scan`; the reference, once the robot
  drives, listens to `/cmd_vel` and, with encoders, publishes `/odom`.
  `topics:` renames them, as for a node. A part and a node cannot have
  the same name: both are nodes.
- **Wires.** `power:` names the battery, regulator, driver or servo
  driver that powers a part; `voltage:` sets an adjustable regulator;
  `port:` connects a part to a board, as `<board>.<port>`: `pi.usb`,
  `pi.uart`, `pi.i2c`, `pi.gpio` (pins, PWM and analog inputs alike),
  `pi.csi`. A part on a board's USB port is powered by it. The checks
  below read them; the simulator does not need them. A project without
  `parts:` keeps the simulated robot of earlier versions: a disc.

Mistakes have a code: KD1203 an unknown part, KD1204 an entry that is
not valid (its name, neither a part nor a shape, a shape without its
sizes, `at:` on the reference), KD1205 a part of the wrong kind (`power:`
that is not a battery), KD1206 an empty `parts:`, KD1207 an unknown part
named by `on:` or `power:`, or an unknown mount, KD1208 parts fixed on
each other in a loop, KD1209 a `joint:` that cannot be (a part on a
servo that slides, a `start:` outside its `range:`, values that are not
one per motion), KD1210 a `link:` that cannot be (a part linked to
itself, a `pitch:` on a joint that is not a screw).

## Checks and the shopping list

The simulated robot runs even when the real one would not: a Pi on a
7.4 V battery, a motor without a driver, two sensors at the same I²C
address. `kd parts --check` (in the project's folder) says what would go
wrong, part by part, with a fix; `kd run` prints the same warnings when
it starts, and the Build tab counts them in its status bar (each one on
the card of its part):

```text
warning[KD1250]: `pi` (Raspberry Pi 4 Model B) gets 7.2 V from the battery `battery`, more than 5.1 V: it may burn
  fix: power it through a regulator set to 5.1 V (an LM2596, `voltage:`)
robot: 0.74 kg, about 225 EUR, `battery` lasts about 1.4 h (1.9 A)
1 problem: the simulated robot runs, the real one may not.
```

| Code   | What is checked                                                                  |
|--------|----------------------------------------------------------------------------------|
| KD1250 | a part gets more than its supply voltage (a motor: more than 1.25 × its rated one) |
| KD1251 | a part gets less than its supply voltage                                         |
| KD1252 | nothing powers a motor, a servo, a driver or a computer (`power:`)                |
| KD1253 | an adjustable regulator powers parts, but its `voltage:` is not set               |
| KD1254 | a driver gives a motor more than it can; a battery or a regulator, at peak, more than it can |
| KD1255 | more motors or servos on a driver than it has outputs                             |
| KD1256 | a port that is not a board's, that the part cannot use, or more parts than the board has ports |
| KD1257 | two parts at the same I²C address on a bus                                       |
| KD1258 | logic levels that do not match (a 5 V sensor on a 3.3 V board)                   |
| KD1259 | a part that talks without a board (`port:`), or a robot without a computer        |
| KD1260 | a servo that cannot hold what it carries, at worst (arm stretched out, 50% of its stall torque) |
| KD1261 | a battery that lasts less than a quarter of an hour                              |
| KD1262 | a motor straight on a battery: nothing controls its speed or direction           |

The values are those of the parts' files, so the checks are as good as
they are (`checked: false` until a person compared them with the
datasheet). Currents are estimates: a motor draws a quarter of the way
from its no-load current to its stall current while it drives.

`kd parts --shopping-list` lists each part, how many, and its indicative
price; `--csv` writes it for a spreadsheet (the Build tab's "Shopping
list" button writes `shopping-list.csv` in the project).

## Servos in the simulator

A part on a servo is on its horn: it turns with it, and so do the parts on
it (an arm, a lidar: a turret). The simulator turns each servo:

- to the angle asked on `/<servo>/angle` (`Float64`, radians, 0 in the
  middle of its travel; renamed with `topics: { angle: ... }`), one node
  per servo, named as in `parts:`;
- at its speed (its `speed` specification, the time for 60°; 60° in
  0.15 s when it has none), within its travel (`travel`, ±90° when it has
  none): asked beyond, it stops at its end, and `kd run` says so once;
- from its `start:` (the angle the Build tab gives its part, 0 by default).

It publishes where every servo is on `/joint_states` (`JointState`: their
names and angles in radians, 25 times a second), which the window follows
to draw the robot. The simulation is kinematic: no gravity, no forces, no
collisions between parts. A servo in a closed loop (`link:`) is not
turned, and its `notes` say so. A robot without wheels on motors on both
sides stays where it is: the window shows it up close, without the keys
that drive.

## Sensors in the simulator

- **Distance sensors** (ultrasonic, infrared, time of flight) look along
  their x, as a lidar: the simulator casts five rays across their
  `field_of_view` (15° when the part does not say) and the closest hit
  within `range_min` to `range_max` is the measure, published as `Range`
  on `/<sensor>/range` at their `rate` (20 Hz when the part does not say).
  Nothing in range is `+inf`, as in ROS 2. On a servo, they turn with it.
  The window draws their cones.
- **IMUs** publish `Imu` on `/imu` at their `rate` (50 Hz when the part
  does not say): the robot's heading (the true one: the simulated IMU does
  not drift), how fast it turns and its acceleration, forward and towards
  the inside of a turn, without gravity, with a little noise. The
  simulated robot changes speed at once, so a start is one step of large
  acceleration. Mounted turned, an IMU still measures in the robot's axes.
- Cameras, line sensors and bumpers are not simulated yet: their parts
  are built and checked, but publish nothing.

## In the code: `Robot()`

`main.py` gets one handle per part, named as in `parts:`:

```python
from kodora import Robot

robot = Robot()  # a node, named `main` by robot.yaml


@robot.every(seconds=0.1)
def drive() -> None:
    if robot.lidar.closest(60) < 0.5:  # m, within 60 degrees in front
        robot.base.drive(0.0, 1.0)  # turn left on the spot (rad/s)
    else:
        robot.base.drive(0.3)  # m/s


robot.spin()
```

| Part                      | Handle                                                                 |
|---------------------------|------------------------------------------------------------------------|
| the reference, when it drives | `drive(speed, turn)`, `stop()`, `pose`, `odom`, `max_speed`, `max_turn` |
| a lidar                   | `closest(width, towards)`, `distance(angle)`, `scan` (angles in degrees) |
| a servo                   | `angle` (read: where it is; set: where to go, in degrees), `asked`, `min_angle`, `max_angle` |
| a distance sensor         | `range`: the closest thing in its cone (m), `math.inf` when nothing |
| an IMU                    | `heading` (degrees), `turn` (rad/s), `measure` (the `Imu` message)     |
| every part                | `name`, `part`, `kind`                                                 |

A handle listens or publishes when it is first used: messages go straight
from the part's node to the robot's. Mistakes have a code: KD1211
`Robot()` in a project without `parts:`, KD1212 a part asked what it
cannot do (`robot.pi.drive()`: the message names the part that can),
KD1213 an unknown part (`robot.lidr`: did you mean `robot.lidar`?).
