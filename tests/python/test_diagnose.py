"""End-to-end tests of the warnings of `kd run`: each common reason why
nodes do not talk to each other gets an explicit message."""

from pathlib import Path

from test_cli import AVOID, kd, kd_run

# A `Chatter` with other fields than the one of the hello template.
OTHER_CHATTER = """
from kodora import Node, msg


@msg
class Chatter:
    text: str


node = Node("imposter")
pub = node.publisher("chatter", Chatter)  # declared, never used
node.spin()
"""

LONELY = """
from kodora import Node, msg


@msg
class Temperature:
    celsius: float


node = Node("lonely")


@node.subscribe("temperature")
def on_temperature(message: Temperature) -> None:
    pass


node.spin()
"""

TYPO = """
from messages import Chatter

from kodora import Node

node = Node("typo")


@node.subscribe("chatterr")
def on_chatter(message: Chatter) -> None:
    pass


node.spin()
"""

# A copy of the talker that forgot to change the node name: `kd run` gives
# it its name in robot.yaml, so it is not a second `talker`.
COPYCAT = """
from kodora import Node

node = Node("talker")
node.spin()
"""


def add_node(project: Path, name: str, code: str) -> None:
    (project / "nodes" / f"{name}.py").write_text(code)
    with (project / "robot.yaml").open("a") as robot:
        robot.write(f"  {name}:\n    run: nodes/{name}.py\n")


def warnings(out: str) -> list[str]:
    return [line for line in out.splitlines() if line.startswith("warning[")]


def test_each_problem_is_explained_once(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    add_node(project, "imposter", OTHER_CHATTER)
    add_node(project, "lonely", LONELY)
    add_node(project, "typo", TYPO)
    add_node(project, "copycat", COPYCAT)

    result = kd_run(project, seconds=12)
    out = result.stdout
    assert sorted(warnings(out)) == [
        "warning[KD1101]: node `typo` listens to /chatterr, but nobody publishes it",
        "warning[KD1102]: node `lonely` listens to /temperature, but nobody publishes it",
        "warning[KD1103]: type mismatch on /chatter: `imposter` publishes Chatter(text: str), "
        "but `listener` expects Chatter(text: str, count: int)",
    ], out
    assert "KD1104" not in out, out
    assert "  did you mean /chatter? (published by `imposter`, `talker`)" in out, out
    # The talker and the listener still talk.
    assert "[listener] received  Chatter(text='hello'" in out, out


def test_typos_in_the_mobile_robot_are_found(tmp_path: Path) -> None:
    assert kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path).returncode == 0
    project = tmp_path / "rover"
    # The node of the car, with topics instead of `Robot()`.
    (project / "main.py").write_text(
        AVOID.replace('"scan"', '"scna"').replace('"cmd_vel"', '"cmd_vell"'), encoding="utf-8"
    )

    out = kd_run(project, seconds=10).stdout
    # The drive waits for its commands: the warning is on its side.
    assert sorted(warnings(out)) == [
        "warning[KD1101]: node `base` listens to /cmd_vel, but nobody publishes it",
        "warning[KD1101]: node `main` listens to /scna, but nobody publishes it",
    ], out
    assert "  did you mean /scan? (published by `lidar`)" in out, out
    assert "  did you mean /cmd_vell? (published by `main`)" in out, out


def test_a_healthy_robot_has_no_warning(tmp_path: Path) -> None:
    assert kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path).returncode == 0
    out = kd_run(tmp_path / "rover", seconds=10).stdout
    assert "Press Ctrl+C to stop." in out, out
    assert warnings(out) == [], out
