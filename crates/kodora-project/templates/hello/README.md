# {{name}}

A robot made with [Kodora](https://github.com/maxoupixou58/kodora).

Open it in the Kodora app and click **▶ Start**. After a change to a file,
click **↻ Restart**. Or, in a terminal, in this folder:

```console
kd run      # start every node listed in robot.yaml (Ctrl+C to stop)
kd doctor   # check that everything is set up correctly
```

- `robot.yaml`: the nodes to start and their parameters.
- `nodes/messages.py`: the messages your nodes exchange.
- `nodes/talker.py`, `nodes/listener.py`: two example nodes.
