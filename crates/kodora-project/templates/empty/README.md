# {{name}}

A simulated mobile robot made with [Kodora](https://github.com/maxoupixou58/kodora),
with no nodes yet.

Open it in the Kodora app and click **▶ Start**. After a change to a file,
click **↻ Restart**. Or, in a terminal, in this folder:

```console
kd run              # the simulator and its window (Ctrl+C or close the window to stop)
kd doctor           # check that everything is set up correctly
```

In the window, the arrow keys (or WASD, ZQSD) drive the robot.

- `robot.yaml`: the simulator (world, noise) and the nodes to start.
- `worlds/room.yaml`: the world (size, start, boxes, cylinders, walls).

To add a node, write a Python script in `nodes/` and list it under `nodes:`
in `robot.yaml`:

```yaml
nodes:
  avoid:
    run: nodes/avoid.py
```
