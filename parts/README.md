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
category: [Sensors, Lidar]        # first level: one of the categories below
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

Categories: Computer boards, I/O boards, Sensors, Motors, Servos, Drivers,
Power, Mechanics.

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

A box can turn around z (`yaw`, degrees); a cylinder stands up (`axis: z`)
or lies along `x` or `y`. Colours: `green`, `blue`, `black`, `dark`, `gray`,
`silver`, `white`, `red`, `yellow`, `orange`, `purple`, `gold`, `clear`.

A chassis gives its `mounts`: `top` (where parts go), at least two
`motor_…`, and `caster` if it has one.
