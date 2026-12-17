# {{name}}

A robot arm made with [Kodora](https://github.com/maxoupixou58/kodora): three
servos on a plate, a Raspberry Pi, a servo driver and a battery, all real
parts.

Open it in the Kodora app and click **Start**: the arm sweeps and its wrist
nods. The **Robot** tab shows it in 3D (the **3D** button, bottom left).
The **Build** tab shows its parts: click one to see its card, drag it to
move it, drop new ones from the library.

`main.py` moves it. Each part of `robot.yaml` is a handle, `robot.<name>`:

```python
robot.shoulder.angle = 45  # degrees: turn the shoulder
print(robot.elbow.angle)   # where the elbow is (degrees)
```

A servo gets to the angle it is asked at its own speed (from its
datasheet), within its travel. The simulation is kinematic: no gravity,
no forces. `kd parts --check` says whether the real servos hold what they
carry, and `kd parts --shopping-list` what to buy.

In a terminal, in this folder:

```console
kd run                               # start the arm, with its window
kd topic echo joint_states --once    # where the servos are (radians)
kd topic pub elbow/angle "{data: 0.5}"   # ask the elbow for 0.5 rad
```

`main.py` asks the elbow for an angle ten times a second: stop it, or take
out its `robot.elbow.angle = ...` line, to see the elbow stay where
`kd topic pub` puts it.
