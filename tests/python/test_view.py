"""End-to-end tests of the simulator window (`kd view`, opened by `kd run`).

Most tests replace the window with a stand-in, so they run anywhere. The
tests that open the real window need a screen: they run when
KODORA_TEST_WINDOW=1 (in the CI, on Linux under a virtual screen).
"""

import os
import re
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest
from test_cli import kd, kd_run

WORLD = "size: [3, 4]\nstart: [1, 2, 0]\nboxes: [{ center: [2, 3], size: [0.5, 0.5] }]\n"

TICKER = """
from kodora import Node

node = Node("ticker")


@node.every(seconds=0.2)
def tick() -> None:
    pass


node.spin()
"""

needs_unix = pytest.mark.skipif(
    sys.platform == "win32", reason="the stand-in window is a shell script"
)
needs_screen = pytest.mark.skipif(
    os.environ.get("KODORA_TEST_WINDOW") != "1", reason="set KODORA_TEST_WINDOW=1 to open windows"
)

# `kd run` looks for a screen in DISPLAY or WAYLAND_DISPLAY (Linux only).
FAKE_SCREEN = {"DISPLAY": ":kodora-test", "WAYLAND_DISPLAY": ""}
NO_SCREEN = {"DISPLAY": "", "WAYLAND_DISPLAY": ""}


def project(tmp_path: Path, with_simulator: bool = True) -> Path:
    simulator = "simulator: { world: world.yaml }\n" if with_simulator else ""
    (tmp_path / "robot.yaml").write_text(
        f"name: rover\n{simulator}nodes:\n  ticker:\n    run: nodes/ticker.py\n"
    )
    (tmp_path / "world.yaml").write_text(WORLD)
    (tmp_path / "nodes").mkdir()
    (tmp_path / "nodes" / "ticker.py").write_text(TICKER)
    return tmp_path


def stand_in_python(tmp_path: Path, window_exit_code: int) -> str:
    """A `python` that runs the nodes for real, but replaces the window with a
    process that quits by itself after 2 s, as if the user closed it."""
    script = tmp_path / "python"
    script.write_text(
        "#!/bin/sh\n"
        'case " $* " in *" -m kodora view "*)\n'
        f"  echo 'pretend window'; sleep 2; exit {window_exit_code};;\n"
        "esac\n"
        f'exec "{sys.executable}" "$@"\n'
    )
    script.chmod(0o755)
    return str(script)


@needs_unix
def test_closing_the_window_stops_everything(tmp_path: Path) -> None:
    robot = project(tmp_path)
    python = stand_in_python(tmp_path, window_exit_code=0)
    started = time.monotonic()
    result = kd_run(robot, seconds=60, python=python, headless=False, env=FAKE_SCREEN)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert "[view  ] opening the window (drive: arrows / WASD / ZQSD)" in out, out
    assert "[view  ] pretend window" in out, out
    assert "[view  ] window closed" in out, out
    assert "Stopping…" in out, out
    assert "[ticker] stopped" in out, out
    # Long before --exit-after.
    assert time.monotonic() - started < 30


@needs_unix
def test_a_crashing_window_does_not_stop_the_robot(tmp_path: Path) -> None:
    robot = project(tmp_path)
    python = stand_in_python(tmp_path, window_exit_code=3)
    result = kd_run(robot, seconds=5, python=python, headless=False, env=FAKE_SCREEN)
    out = result.stdout
    assert result.returncode == 1, out + result.stderr
    crash = out.index("[view  ] the window stopped with an error (the robot keeps running")
    # The robot ran until --exit-after, after the crash.
    assert out.index("Stopping…") > crash, out
    assert "[ticker] stopped" in out, out


@pytest.mark.skipif(sys.platform != "linux", reason="Linux tells whether there is a screen")
def test_without_a_screen_the_robot_runs_without_window(tmp_path: Path) -> None:
    result = kd_run(project(tmp_path), seconds=2, headless=False, env=NO_SCREEN)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert "[view  ] no screen found: running without the window" in out, out
    assert "[ticker] stopped" in out, out


def test_headless_never_mentions_the_window(tmp_path: Path) -> None:
    result = kd_run(project(tmp_path), seconds=2)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "[view" not in result.stdout


def test_view_needs_a_simulator(tmp_path: Path) -> None:
    result = kd("view", cwd=project(tmp_path, with_simulator=False))
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0707]: robot.yaml has no `simulator:` section")


def test_view_needs_a_running_robot(tmp_path: Path) -> None:
    # A port where nothing listens.
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    endpoint = {"KODORA_ENDPOINT": f"127.0.0.1:{port}"}
    result = kd("view", cwd=project(tmp_path), env=endpoint)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0303]: cannot reach the Kodora router"), result.stderr


@needs_screen
def test_kd_run_opens_and_closes_the_window(tmp_path: Path) -> None:
    result = kd_run(project(tmp_path), seconds=8, headless=False)
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert "[view  ] opening the window" in out, out
    # (Mesa may warn about the virtual screen: only Kodora's errors count.)
    assert "error[" not in out, out
    assert "stopped with an error" not in out, out
    assert "[view  ] closed" in out, out


@needs_screen
def test_window_screenshot(tmp_path: Path) -> None:
    robot = project(tmp_path)
    # kd run must stop by itself: if it were killed, its nodes would keep
    # running (and, on Windows, keep its output open, so reading it would
    # never end).
    run = subprocess.Popen(
        [sys.executable, "-m", "kodora", "run", "--python", sys.executable]
        + ["--exit-after", "15", "--headless"],
        cwd=robot,
        stdout=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    assert run.stdout is not None
    header = run.stdout.readline()
    endpoint = re.search(r"router (\S+)", header)
    assert endpoint, header
    shot = tmp_path / "shot.png"
    result = kd(
        "view",
        "--screenshot",
        str(shot),
        "--exit-after",
        "3",
        cwd=robot,
        env={"KODORA_ENDPOINT": endpoint.group(1)},
    )
    out, _ = run.communicate(timeout=60)
    assert result.returncode == 0, result.stdout + result.stderr
    assert run.returncode == 0, header + out
    data = shot.read_bytes()
    assert data.startswith(b"\x89PNG\r\n\x1a\n")
    width = int.from_bytes(data[16:20], "big")
    height = int.from_bytes(data[20:24], "big")
    assert (width, height) == (960, 720)
    # A blank image compresses to a few hundred bytes; the world, the robot
    # and the lidar rays take much more.
    assert len(data) > 20_000, len(data)
