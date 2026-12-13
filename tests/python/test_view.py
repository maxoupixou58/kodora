"""End-to-end tests of the window (`kd view`, opened by `kd run`).

Most tests replace the window with a stand-in, so they run anywhere. The
tests that open the real window need a screen: they run when
KODORA_TEST_WINDOW=1 (in the CI, on Linux under a virtual screen).
"""

import os
import re
import socket
import struct
import subprocess
import sys
import time
import zlib
from collections import Counter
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


@needs_unix
def test_the_window_opens_without_a_simulator(tmp_path: Path) -> None:
    robot = project(tmp_path, with_simulator=False)
    python = stand_in_python(tmp_path, window_exit_code=0)
    result = kd_run(robot, seconds=60, python=python, headless=False, env=FAKE_SCREEN)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    # No simulator: nothing to drive.
    assert "[view  ] opening the window\n" in out, out
    assert "[view  ] window closed" in out, out


def test_view_needs_a_robot_running_here(tmp_path: Path) -> None:
    result = kd("view", cwd=project(tmp_path))
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0709]: no robot is running in"), result.stderr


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


def png_colors(data: bytes) -> tuple[int, int, Counter[bytes]]:
    """Width, height, and how many pixels of each color (RGB) a screenshot of
    the window has (8-bit RGBA PNG, as the window saves them)."""
    assert data.startswith(b"\x89PNG\r\n\x1a\n")
    pos, compressed = 8, b""
    width = height = 0
    while pos < len(data):
        length, kind = struct.unpack(">I4s", data[pos : pos + 8])
        chunk = data[pos + 8 : pos + 8 + length]
        if kind == b"IHDR":
            width, height, depth, color = struct.unpack(">IIBB", chunk[:10])
            assert (depth, color) == (8, 6), "8-bit RGBA expected"
        elif kind == b"IDAT":
            compressed += chunk
        pos += 12 + length
    raw = zlib.decompress(compressed)
    stride = width * 4
    colors: Counter[bytes] = Counter()
    previous = bytearray(stride)
    for y in range(height):
        start = y * (stride + 1)
        kind, line = raw[start], bytearray(raw[start + 1 : start + 1 + stride])
        # Undo the PNG filter of the line.
        for x in range(stride):
            left = line[x - 4] if x >= 4 else 0
            up = previous[x]
            up_left = previous[x - 4] if x >= 4 else 0
            if kind == 1:
                line[x] = (line[x] + left) & 255
            elif kind == 2:
                line[x] = (line[x] + up) & 255
            elif kind == 3:
                line[x] = (line[x] + (left + up) // 2) & 255
            elif kind == 4:
                guess = left + up - up_left
                distances = (abs(guess - left), abs(guess - up), abs(guess - up_left))
                best = (left, up, up_left)[distances.index(min(distances))]
                line[x] = (line[x] + best) & 255
        colors.update(bytes(line[x : x + 3]) for x in range(0, stride, 4))
        previous = line
    return width, height, colors


# Colors of the graph's cards (see crates/kodora-view/src/node_card.rs): the
# header of a card is tinted by its kind.
SIMULATOR = bytes((82, 70, 59))
SCRIPT = bytes((54, 78, 73))
CARD = bytes((33, 37, 44))
# The outline of the selected card.
SELECTED = bytes((120, 180, 255))
# Warnings (crates/kodora-view/src/style.rs).
WARNING = bytes((255, 180, 70))


def screenshots(robot: Path, views: list[list[str]], seconds: float = 3) -> list[bytes]:
    """Runs `robot`, then opens the window once for each of `views` (the
    options of `kd view`) and takes a screenshot after `seconds`."""
    # kd run must stop by itself: if it were killed, its nodes would keep
    # running (and, on Windows, keep its output open, so reading it would
    # never end).
    run = subprocess.Popen(
        [sys.executable, "-m", "kodora", "run", "--python", sys.executable]
        + ["--exit-after", str(5 + (seconds + 3) * len(views)), "--headless"],
        cwd=robot,
        stdout=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    assert run.stdout is not None
    header = run.stdout.readline()
    endpoint = re.search(r"router (\S+)", header)
    assert endpoint, header
    shots = []
    for index, options in enumerate(views):
        shot = robot / f"shot{index}.png"
        result = kd(
            "view",
            *options,
            "--screenshot",
            str(shot),
            "--exit-after",
            str(seconds),
            cwd=robot,
            env={"KODORA_ENDPOINT": endpoint.group(1)},
        )
        assert result.returncode == 0, result.stdout + result.stderr
        shots.append(shot.read_bytes())
    out, _ = run.communicate(timeout=60)
    assert run.returncode == 0, header + out
    return shots


@needs_screen
def test_window_tabs(tmp_path: Path) -> None:
    tabs = ["robot", "graph", "topics", "logs"]
    shots = screenshots(project(tmp_path), [["--tab", tab] for tab in tabs])
    assert len(set(shots)) == len(tabs), "every tab looks different"
    colors = {}
    for tab, shot in zip(tabs, shots, strict=True):
        width, height, colors[tab] = png_colors(shot)
        assert (width, height) == (960, 720), tab
    # A blank image compresses to a few hundred bytes; the world, the robot
    # and the lidar rays take much more.
    assert len(shots[0]) > 20_000, len(shots[0])
    # The graph: the cards of `sim` and `ticker`.
    assert colors["graph"][SIMULATOR] > 3_000, colors["graph"][SIMULATOR]
    assert colors["graph"][SCRIPT] > 3_000, colors["graph"][SCRIPT]
    assert colors["graph"][CARD] > 20_000, colors["graph"][CARD]
    assert colors["robot"][SIMULATOR] == 0


# The chassis-2wd-acrylic plate (parts/mechanics/chassis-2wd-acrylic.yaml),
# and its top as the 3D view shades it (our colours: the panels around
# follow the system's light or dark theme).
ACRYLIC = bytes((170, 205, 215))
ACRYLIC_TOP = bytes((152, 183, 192))


@needs_screen
def test_a_robot_made_of_parts_in_the_window(tmp_path: Path) -> None:
    robot = project(tmp_path)
    (robot / "robot.yaml").write_text(
        "name: rover\nparts:\n"
        "  base: { part: chassis-2wd-acrylic }\n"
        "  motor_left: { part: tt-motor-1-48, at: motor_left }\n"
        "  motor_right: { part: tt-motor-1-48, at: motor_right }\n"
        "  wheel_left: { part: wheel-65mm, on: motor_left }\n"
        "  wheel_right: { part: wheel-65mm, on: motor_right }\n"
        "  lidar: { part: ld19, at: [0.03, 0, 0.002] }\n"
        "simulator: { world: world.yaml }\n"
        "nodes:\n  ticker:\n    run: nodes/ticker.py\n"
    )
    # A small world: the robot is large on the screen.
    (robot / "world.yaml").write_text("size: [1.0, 0.8]\nstart: [0.5, 0.4, 0.3]\n")
    flat, solid, graph, build = screenshots(
        robot, [["--tab", "robot"], ["--3d"], ["--tab", "graph"], ["--tab", "build"]]
    )
    # From above, the plate in its colour; in 3D, its faces are shaded.
    assert png_colors(flat)[2][ACRYLIC] > 5_000, png_colors(flat)[2][ACRYLIC]
    assert solid != flat and len(solid) > 20_000, len(solid)
    # A card for each part that talks (`base`, `lidar`) instead of `sim`.
    _, _, colors = png_colors(graph)
    assert colors[SIMULATOR] > 6_000, colors[SIMULATOR]
    assert colors[SCRIPT] > 3_000, colors[SCRIPT]
    # The Build tab: the robot large in 3D (the Robot tab, shown instead
    # when the tab is not there, is from above).
    _, _, colors = png_colors(build)
    assert colors[ACRYLIC_TOP] > 8_000, colors[ACRYLIC_TOP]
    assert png_colors(solid)[2][ACRYLIC_TOP] < colors[ACRYLIC_TOP] / 2


@needs_screen
def test_without_a_simulator_the_window_shows_the_graph(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    [shot] = screenshots(tmp_path / "hello", [[]])
    _, _, colors = png_colors(shot)
    # talker → listener: two cards of scripts, no simulator.
    assert colors[SCRIPT] > 8_000, colors[SCRIPT]
    assert colors[SIMULATOR] == 0, colors[SIMULATOR]
    assert colors[WARNING] == 0, "no problem"


@needs_screen
def test_the_graph_shows_problems(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    robot = tmp_path / "hello"
    listener = robot / "nodes" / "listener.py"
    listener.write_text(listener.read_text().replace('"chatter"', '"chater"'))
    # The window waits for the system to be quiet for 3 s before checking
    # (and the nodes start slowly on the Windows runners).
    [shot] = screenshots(robot, [[]], seconds=8)
    _, _, colors = png_colors(shot)
    # The warning, its count in the tab bar, and `listener` outlined (a
    # healthy robot has none: see the test above).
    assert colors[WARNING] > 300, colors[WARNING]


@needs_screen
def test_clicking_a_node_opens_its_panel(tmp_path: Path) -> None:
    graph, panel = screenshots(project(tmp_path), [["--tab", "graph"], ["--node", "sim"]])
    _, _, without = png_colors(graph)
    _, _, opened = png_colors(panel)
    # The selected node is outlined.
    assert opened[SELECTED] > without[SELECTED] + 300, (without[SELECTED], opened[SELECTED])
    # The graph is still there, beside the panel.
    assert opened[SIMULATOR] > 3_000, opened[SIMULATOR]
