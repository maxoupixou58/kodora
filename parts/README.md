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
`regulator`, `chassis`, `wheel`, `caster`.

## Shapes and positions

Meters; x forward, y to the left, z up. `at` is a block's center, from the
part's origin:

- most parts: the middle of their base (they stand on what holds them);
- motors: the center of the wheel on their shaft; the shaft points to +y,
  the body goes toward −y (a motor on the right side is turned around);
- wheels: their center;
- casters: where the ball touches the floor.

Blocks are boxes (`size`), cylinders (`radius`, `height`), spheres
(`radius`), tori (`radius` to the middle of the tube, `tube`), pyramids
(`size`, the tip up) and cones (`radius`, `height`). A box or a pyramid can
turn around z (`yaw`, degrees); a cylinder, a torus or a cone stands up
(`axis: z`) or lies along `x` or `y` (a cone's tip toward the axis's end).
Colours: `green`, `blue`, `black`, `dark`, `gray`,
`silver`, `white`, `red`, `yellow`, `orange`, `purple`, `gold`, `clear`.

A chassis gives its `mounts`: `top` (where parts go), at least two
`motor_…`, and `caster` if it has one.

## A robot made of parts

The `parts:` section of a project's robot.yaml builds the robot from these
parts. The simulator then follows them, and the graph shows a node for
each part that talks:

```yaml
name: rover
parts:
  chassis: { part: chassis-2wd-acrylic }
  base:    { drive: differential, motors: jga25-370-encoder, wheels: wheel-65mm, driver: driver }
  driver:  { part: l298n, at: [-0.06, 0, 0], power: battery }
  battery: { part: holder-2x18650, at: [-0.02, 0.04, 0] }
  caster:  { part: ball-caster, at: caster }
  lidar:   { part: rplidar-a1, at: [0.04, 0, 0.05], topics: { scan: front/scan } }
simulator: { world: worlds/room.yaml }
nodes:
  avoid: { run: nodes/avoid.py, topics: { scan: front/scan } }
```

- **One chassis.** Every other part is placed on it. `at` is in meters
  from the middle of its top (x forward, y to the left, z up), or the name
  of one of its mounts (`at: caster`). `yaw` turns a part, in degrees.
- **A drive is not a part.** `drive: differential` puts one motor on each
  `motor_…` mount of the chassis, with a wheel on it. Its top speed comes
  from the motors under the voltage they really get: the battery that
  powers the driver (`power:`), less what the driver loses. The speed is
  the no-load one, so a real robot, loaded, goes a little slower. Without
  a `driver:`, the motors get their rated voltage. `kd run` explains the
  calculation.
- **The simulator follows the hardware.** The robot's outline (for
  collisions) holds all of its parts. Each lidar scans from where it is,
  with its range, rate, number of rays and noise. Motors without encoders
  give no odometry: no `/odom`.
- **Topics.** A lidar publishes `/scan`; a drive listens to `/cmd_vel`
  and, with encoders, publishes `/odom`. `topics:` renames them, as for a
  node. A part and a node cannot have the same name: both are nodes.
- `power:` names the battery or regulator that powers a part; `voltage:`
  sets an adjustable regulator; `port:` (`pi.usb`) is written down for the
  checks to come. A project without `parts:` keeps the simulated robot of
  earlier versions: a disc.

Mistakes have a code: KD1203 an unknown part, KD1204 an entry that is
not valid (its name, or neither a part nor a drive), KD1205 a part of the
wrong kind (`motors:` that are not motors), KD1206 no chassis, several, or
several drives, KD1207 an unknown reference or mount.
