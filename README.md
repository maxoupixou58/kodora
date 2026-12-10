# Kodora

**Robotics made simple.** From a fresh laptop to robot nodes talking to each
other in a few minutes, on Windows and Linux. Write your nodes in Python; no
ROS install, no build step, no workspace to source.

> **Status: pre-alpha (v0.1 in progress).** Publish/subscribe between Python
> nodes works. The simulator, the web UI and ROS 2 interoperability come
> next: see the [roadmap](ROADMAP.md) and the [vision](VISION.md).

## Quick start

You only need [uv](https://docs.astral.sh/uv/getting-started/installation/)
(`winget install --id astral-sh.uv -e` on Windows).

```console
uv tool install kodora      # once published on PyPI, see "Try it today" below
kd new my_robot
cd my_robot
kd run
```

```text
kodora 0.0.1 · robot `my_robot` · 2 node(s) · router 127.0.0.1:53012
[talker  ] started (nodes/talker.py)
[listener] started (nodes/listener.py)
Press Ctrl+C to stop.
[talker  ] published Chatter(text='hello', count=1)
[listener] received  Chatter(text='hello', count=1)
```

### Try it today (before the first release)

Kodora is not on PyPI yet. Every commit on `main` builds ready-to-install
packages (wheels). With the [GitHub CLI](https://cli.github.com/), on Windows
(PowerShell):

```powershell
gh run download --repo maxoupixou58/kodora --name wheels-windows-x64 --dir $HOME\kodora-wheel
$wheel = (Get-ChildItem $HOME\kodora-wheel\*.whl).FullName
uv tool install $wheel
kd new my_robot --kodora-source $wheel
cd my_robot
kd run
```

On Linux, use `--name wheels-linux-x86_64` and `wheel=$(ls ~/kodora-wheel/*.whl)`.

If `uv tool install` says that the wheel *is compatible with Windows
(`win_amd64`), but you're on Windows (`win32`)*, the Python that uv found
first is a 32-bit one: download `--name wheels-windows-x86` instead. Once
Kodora is on PyPI, uv will pick the right package by itself.

## Your first nodes

A project is a `robot.yaml` and a few Python scripts:

```yaml
# robot.yaml
name: my_robot
nodes:
  talker:
    run: nodes/talker.py
    params:
      rate_hz: 2
  listener:
    run: nodes/listener.py
```

Messages are plain Python classes, defined once and shared by every node:

```python
# nodes/messages.py
from kodora import msg

@msg
class Chatter:
    text: str
    count: int
```

```python
# nodes/talker.py
from messages import Chatter
from kodora import Node

node = Node("talker")
pub = node.publisher("chatter", Chatter)

@node.every(seconds=1 / node.params.get("rate_hz", 1))
def tick() -> None:
    pub.publish(Chatter(text="hello", count=1))

node.spin()
```

```python
# nodes/listener.py
from messages import Chatter
from kodora import Node

node = Node("listener")

@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    print(f"received {message}")

node.spin()
```

Message fields can be `bool`, `int`, `float`, `str`, `bytes`, `list[...]`,
other `@msg` classes, or sized numbers such as `kodora.i32` and `kodora.f32`.

## Commands

| Command | What it does |
|---|---|
| `kd new <name>` | Create a project with two example nodes |
| `kd run` | Start every node of `robot.yaml` (Ctrl+C to stop) |
| `kd doctor` | Check your setup and explain how to fix problems |

`kd` is a short alias of `kodora`.

## Clear errors

Every error has a code and says how to fix it. For example, if two nodes use
different definitions of a message on the same topic:

```text
error[KD0401] in node `listener`: type mismatch on topic `/chatter`: node `talker`
publishes Chatter(text: str, count: int), but this subscriber expects Chatter(text: str).
Fix: use the same message definition on both sides (same name, same fields in the
same order, same types).
```

## How it works

- The core, the CLI and (soon) the simulator are written in **Rust**; you
  write **Python**.
- Nodes talk through [Zenoh](https://zenoh.io). `kd run` starts a router that
  only listens on `127.0.0.1`: nothing is exposed to your network and no
  firewall prompt appears.
- Messages are encoded in CDR, the ROS 2 wire format, to prepare direct ROS 2
  interoperability.

## Contributing

See [CLAUDE.md](CLAUDE.md) for the build and test commands and the working
rules (every feature comes with tests; CI runs on Windows and Linux).

## License

Licensed under the [Apache License, Version 2.0](LICENSE).
