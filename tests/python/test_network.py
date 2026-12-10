"""End-to-end tests of the robots of the local network: `kd run --network`,
`kd robots` and `--robot`."""

import json
import os
import re
import time
from collections.abc import Iterator
from pathlib import Path

import pytest
from test_cli import kd
from test_live import running, wait_for

# A name of its own, in case other robots run on the same network.
NAME = f"netbot_{os.getpid()}"


def test_without_robots_on_the_network(tmp_path: Path) -> None:
    # Runs before the robot of this module starts.
    result = kd("robots", cwd=tmp_path)
    if result.returncode == 0:
        pytest.skip(f"other robots run on this network:\n{result.stdout}")
    assert "error[KD1001]: no robot found on the local network" in result.stderr
    assert "kd run --network" in result.stderr


@pytest.fixture(scope="module")
def netbot(tmp_path_factory: pytest.TempPathFactory) -> Iterator[tuple[Path, Path]]:
    """A hello robot visible on the network; yields the project and the
    output of `kd run`."""
    root = tmp_path_factory.mktemp("network")
    assert kd("new", "hello", cwd=root).returncode == 0
    project = root / "hello"
    config = project / "robot.yaml"
    config.write_text(re.sub(r"(?m)^name: .*$", f"name: {NAME}", config.read_text()))
    with running(project, "--network") as log:
        wait_for(project, "node", "list", expected="listener")
        yield project, log


def robots_list(cwd: Path) -> str:
    """`kd robots`, until it finds this module's robot (discovery may miss
    a robot that just started)."""
    deadline = time.monotonic() + 30
    while True:
        result = kd("robots", cwd=cwd)
        if NAME in result.stdout:
            return result.stdout
        assert time.monotonic() < deadline, result.stdout + result.stderr
        time.sleep(0.5)


def test_kd_run_says_who_can_see_the_robot(netbot: tuple[Path, Path]) -> None:
    _, log = netbot
    out = log.read_text(encoding="utf-8")
    assert "network: anyone on the local network can see and control this robot" in out
    assert f"kd view --robot {NAME}" in out


def test_kd_robots_lists_the_robot(netbot: tuple[Path, Path], tmp_path: Path) -> None:
    out = robots_list(tmp_path)
    assert out.splitlines()[0].split() == ["ROBOT", "ADDRESS", "VERSION", "NODES", "COMPUTER"]
    assert re.search(
        rf"^{NAME}\s+\S+\s+kodora \S+\s+2 node\(s\)\s+.*\(this computer\)$", out, re.M
    ), out


def test_a_robot_is_reached_by_name_from_anywhere(
    netbot: tuple[Path, Path], tmp_path: Path
) -> None:
    robots_list(tmp_path)
    # Not in the project folder: `--robot` says which robot.
    result = kd("node", "list", "--robot", NAME, cwd=tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    assert re.search(r"^talker\s+nodes/talker\.py\s+/chatter\s+-$", result.stdout, re.M)
    assert re.search(r"^listener\s+nodes/listener\.py\s+-\s+/chatter$", result.stdout, re.M)


def test_a_robot_is_reached_by_address(netbot: tuple[Path, Path], tmp_path: Path) -> None:
    out = robots_list(tmp_path)
    [address] = [line.split()[1] for line in out.splitlines() if line.startswith(NAME)]
    result = kd("topic", "echo", "chatter", "--once", "--robot", address, cwd=tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.startswith("--- /chatter (Chatter from talker)"), result.stdout

    # Without discovery: the router's own address works too.
    project, _ = netbot
    run = json.loads((project / ".kodora" / "run.json").read_text(encoding="utf-8"))
    result = kd("service", "list", "--robot", run["endpoint"], cwd=tmp_path)
    assert result.returncode == 0, result.stdout + result.stderr


def test_unknown_robots_are_explained(netbot: tuple[Path, Path], tmp_path: Path) -> None:
    robots_list(tmp_path)
    typo = NAME.replace("netbot", "netbto")
    result = kd("param", "list", "--robot", typo, cwd=tmp_path)
    assert result.returncode == 1
    assert f"error[KD1003]: no robot called `{typo}` on the local network" in result.stderr
    assert f"did you mean `{NAME}`?" in result.stderr

    # Nothing listens on port 1.
    result = kd("node", "list", "--robot", "127.0.0.1:1", cwd=tmp_path)
    assert result.returncode == 1
    assert "error[KD1001]: no robot answers at 127.0.0.1:1" in result.stderr
