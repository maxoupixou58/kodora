"""End-to-end tests of the commands that look at a running robot:
`kd node list`, `kd topic list|echo|hz|pub`, `kd service list|call`,
`kd param list|get|set`."""

import re
import subprocess
import sys
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path

import pytest
from test_cli import kd

# Where the world of the mobile-robot template puts the robot.
START = (1.0, 1.0)


@contextmanager
def running(project: Path, *options: str) -> Iterator[Path]:
    """Runs `kd run` with `options` in the background; yields the file
    receiving its output."""
    log = project / "kd-run.log"
    with log.open("w", encoding="utf-8") as output:
        # The output goes to a file, not a pipe: nothing can block on it.
        process = subprocess.Popen(
            [sys.executable, "-m", "kodora", "run", "--python", sys.executable, "--headless"]
            + list(options),
            cwd=project,
            stdout=output,
            stderr=subprocess.STDOUT,
        )
        try:
            deadline = time.monotonic() + 60
            while not (project / ".kodora" / "run.json").exists():
                assert process.poll() is None, log.read_text(encoding="utf-8")
                assert time.monotonic() < deadline, "kd run did not start"
                time.sleep(0.1)
            yield log
        finally:
            # The nodes end with kd run, even when it is killed.
            process.kill()
            process.wait(timeout=30)


def wait_for(project: Path, *args: str, expected: str) -> str:
    """Runs a kd command until its output contains `expected` (nodes take a
    moment to start)."""
    deadline = time.monotonic() + 30
    while True:
        result = kd(*args, cwd=project)
        if expected in result.stdout:
            return result.stdout
        assert time.monotonic() < deadline, result.stdout + result.stderr
        time.sleep(0.3)


@pytest.fixture(scope="module")
def rover(tmp_path_factory: pytest.TempPathFactory) -> Iterator[Path]:
    """A mobile-robot project, running for all the tests of this module."""
    root = tmp_path_factory.mktemp("rover")
    assert kd("new", "rover", "--template", "mobile-robot", cwd=root).returncode == 0
    project = root / "rover"
    with running(project):
        wait_for(project, "node", "list", expected="avoid")
        yield project


@pytest.fixture(scope="module")
def hello(tmp_path_factory: pytest.TempPathFactory) -> Iterator[tuple[Path, Path]]:
    """A hello project, running; yields the project and the kd run output."""
    root = tmp_path_factory.mktemp("hello")
    assert kd("new", "hello", cwd=root).returncode == 0
    project = root / "hello"
    with running(project) as log:
        wait_for(project, "node", "list", expected="listener")
        yield project, log


def test_node_list_shows_each_node(rover: Path) -> None:
    out = wait_for(rover, "node", "list", expected="/scan")
    lines = out.splitlines()
    assert lines[0].split() == ["NODE", "PROGRAM", "PUBLISHES", "LISTENS", "TO", "SERVICES"], out
    assert re.search(r"^avoid\s+nodes/avoid\.py\s+/cmd_vel\s+/scan\s+-$", out, re.M), out
    assert re.search(
        r"^sim\s+simulator\s+/scan /odom /sim/pose\s+/cmd_vel /cmd_vel/teleop\s+/sim/reset$",
        out,
        re.M,
    ), out
    # The command's own node is hidden, unless asked for.
    assert "_kd_" not in out
    assert "_kd_node_" in kd("node", "list", "--all", cwd=rover).stdout


def test_node_list_works_from_a_subfolder(rover: Path) -> None:
    result = kd("node", "list", cwd=rover / "nodes")
    assert "avoid" in result.stdout, result.stdout + result.stderr


def test_topic_list_shows_types_rates_and_nodes(rover: Path) -> None:
    result = kd("topic", "list", cwd=rover)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert re.search(r"^/scan\s+LaserScan\s+\d+\.\d Hz\s+sim\s+avoid$", out, re.M), out
    assert re.search(r"^/cmd_vel\s+Twist\s+\d+\.\d Hz\s+avoid\s+sim$", out, re.M), out
    # Nobody drives with the keyboard: a silent topic.
    assert re.search(r"^/cmd_vel/teleop\s+Twist\s+-\s+-\s+sim$", out, re.M), out


def test_topic_echo_decodes_any_message(rover: Path) -> None:
    result = kd("topic", "echo", "odom", "--once", cwd=rover)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert out.startswith("--- /odom (Odometry from sim)\npose:\n  position:\n    x: "), out
    assert "\ntwist:\n  linear:\n" in out, out

    scan = kd("topic", "echo", "/scan", "--once", cwd=rover).stdout
    assert re.search(r"^ranges: \[[^\]]*\.\.\. \(180 items\)\]$", scan, re.M), scan
    full = kd("topic", "echo", "/scan", "--once", "--full", cwd=rover).stdout
    assert "items)" not in full, full


def test_topic_echo_waits_for_a_topic_nobody_publishes(rover: Path) -> None:
    result = kd("topic", "echo", "nothing", "--exit-after", "1", cwd=rover)
    assert result.returncode == 0, result.stderr
    assert "Nobody publishes /nothing yet" in result.stderr, result.stderr
    assert "did you mean" not in result.stderr, result.stderr
    assert result.stdout == ""

    result = kd("topic", "echo", "scna", "--exit-after", "0.5", cwd=rover)
    assert "Nobody publishes /scna yet" in result.stderr, result.stderr
    assert "  did you mean /scan?" in result.stderr, result.stderr


def test_topic_hz_measures_the_rate(rover: Path) -> None:
    result = kd("topic", "hz", "sim/pose", "--exit-after", "3.5", cwd=rover)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    rates = [float(rate) for rate in re.findall(r"^\s*(\d+\.\d) Hz\s+gaps .* from sim$", out, re.M)]
    assert rates, out
    # The simulator publishes its pose 50 times per second.
    assert all(40 <= rate <= 60 for rate in rates), out


def test_topic_pub_finds_the_type_from_the_subscriber(hello: tuple[Path, Path]) -> None:
    project, log = hello
    result = kd("topic", "pub", "chatter", "{text: from kd, count: 42}", "--once", cwd=project)
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'Sent Chatter {text: "from kd", count: 42} on /chatter' in result.stdout
    deadline = time.monotonic() + 10
    expected = "[listener] received  Chatter(text='from kd', count=42)"
    while expected not in log.read_text(encoding="utf-8"):
        assert time.monotonic() < deadline, log.read_text(encoding="utf-8")
        time.sleep(0.2)


def test_topic_pub_explains_bad_messages(hello: tuple[Path, Path]) -> None:
    project, _ = hello
    result = kd("topic", "pub", "chatter", "{txt: hi}", "--once", cwd=project)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0207]: `Chatter` has no field `txt`"), result.stderr
    assert 'write a Chatter like this (missing fields are 0): "{text: "", count: 0}"' in (
        result.stderr
    )

    result = kd("topic", "pub", "chatterr", "{text: hi}", cwd=project)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0710]: cannot tell the message type of /chatterr")


def test_node_list_shows_the_program_of_each_node(hello: tuple[Path, Path]) -> None:
    project, _ = hello
    out = kd("node", "list", cwd=project).stdout
    assert re.search(r"^listener\s+nodes/listener\.py\s+-\s+/chatter$", out, re.M), out
    assert re.search(r"^talker\s+nodes/talker\.py\s+/chatter\s+-$", out, re.M), out


def test_doctor_checks_the_running_robot(rover: Path) -> None:
    out = kd("doctor", cwd=rover).stdout
    assert "The robot `rover` is running (router 127.0.0.1:" in out, out
    assert re.search(r"^  avoid\s+nodes/avoid\.py\s+/cmd_vel\s+/scan\s+-$", out, re.M), out
    assert re.search(r"^  /scan\s+LaserScan\s+\d+\.\d Hz\s+sim\s+avoid$", out, re.M), out
    assert "✓ the nodes agree on their topics" in out, out
    assert out.endswith("All good!\n"), out


def test_service_list_shows_the_simulator_reset(rover: Path) -> None:
    out = kd("service", "list", cwd=rover).stdout
    assert out.splitlines()[0].split() == ["SERVICE", "REQUEST", "ANSWER", "NODE"], out
    assert re.search(r"^/sim/reset\s+Empty\s+Empty\s+sim$", out, re.M), out


def test_service_call_resets_the_robot(rover: Path) -> None:
    # Let the robot drive away from the start for a moment.
    time.sleep(1.0)
    result = kd("service", "call", "sim/reset", cwd=rover)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout == "Called /sim/reset: done (`sim` answered Empty).\n"
    log = (rover / "kd-run.log").read_text(encoding="utf-8")
    assert re.search(r"\[sim\s*\] the robot is back at the start \(/sim/reset\)", log), log
    # Just after the reset, the robot is still close to the start.
    pose = kd("topic", "echo", "sim/pose", "--once", cwd=rover).stdout
    x = float(re.search(r"^\s+x: (\S+)$", pose, re.M).group(1))  # type: ignore[union-attr]
    y = float(re.search(r"^\s+y: (\S+)$", pose, re.M).group(1))  # type: ignore[union-attr]
    assert abs(x - START[0]) < 0.6 and abs(y - START[1]) < 0.6, pose


def test_service_call_explains_mistakes(rover: Path) -> None:
    result = kd("service", "call", "sim/rest", cwd=rover)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0901]: no node offers the service `/sim/rest`.")
    assert "did you mean `/sim/reset`? (offered by `sim`)" in result.stderr

    result = kd("service", "call", "sim/reset", "{x: 1}", cwd=rover)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0207]: `Empty` has no field `x`"), result.stderr


def test_param_set_changes_the_speed_while_the_robot_runs(rover: Path) -> None:
    out = kd("param", "list", cwd=rover).stdout
    assert re.search(r"^avoid\.safe_distance\s+0\.5$", out, re.M), out
    assert re.search(r"^avoid\.speed\s+0\.3$", out, re.M), out

    result = kd("param", "set", "avoid.speed", "0.5", cwd=rover)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.startswith("avoid.speed: 0.3 → 0.5\n"), result.stdout
    assert kd("param", "get", "avoid.speed", cwd=rover).stdout == "0.5\n"
    # The node says so in the output of `kd run`.
    log = rover / "kd-run.log"
    deadline = time.monotonic() + 10
    while "parameter `speed` changed to 0.5" not in log.read_text(encoding="utf-8"):
        assert time.monotonic() < deadline, log.read_text(encoding="utf-8")
        time.sleep(0.1)
    # Back to the value of robot.yaml, for the other tests.
    assert kd("param", "set", "avoid.speed", "0.3", cwd=rover).returncode == 0


def test_commands_say_when_no_robot_runs(tmp_path: Path) -> None:
    assert kd("new", "idle", cwd=tmp_path).returncode == 0
    result = kd("topic", "list", cwd=tmp_path / "idle")
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0709]: no robot is running in "), result.stderr
    assert "kd run" in result.stderr

    result = kd("node", "list", cwd=tmp_path)
    assert result.returncode == 1
    assert result.stderr.startswith(
        "error[KD0709]: no robot here: this folder is not in a robot project"
    ), result.stderr
