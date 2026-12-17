"""End-to-end tests of the `kd` command: kd new, then kd run."""

import json
import os
import queue
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest


def kd(
    *args: str, cwd: Path, timeout: float = 120, env: dict[str, str] | None = None
) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "kodora", *args],
        cwd=cwd,
        env={**os.environ, **env} if env else None,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
        check=False,
    )


# The robot of the mobile-robot template before it was made of parts: the
# simulator's round robot, and a node `avoid` that uses topics. The tests of
# the commands look at its node `sim`.
DISC_ROVER = """\
name: rover
simulator:
  world: worlds/room.yaml
  noise: true
nodes:
  avoid:
    run: nodes/avoid.py
    params:
      speed: 0.3            # m/s
      safe_distance: 0.5    # m
"""

AVOID = """\
\"\"\"Drives the robot straight ahead, and turns away from what the lidar sees.\"\"\"

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("avoid")
cmd = node.publisher("cmd_vel", Twist)
# Parameters, set in robot.yaml. Change them while the robot runs, for
# example: kd param set avoid.speed 0.5
node.param("speed", 0.3)  # m/s
node.param("safe_distance", 0.5)  # m


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    # The closest obstacle in front: angles in radians, 0.5 rad is about 30°.
    front = min(scan.ranges_between(-0.5, 0.5))
    if front < node.params["safe_distance"]:
        cmd.publish(Twist.drive(0.0, 1.0))  # turn left on the spot (1 rad/s)
    else:
        cmd.publish(Twist.drive(node.params["speed"], 0.0))  # go straight


node.spin()
"""


def disc_rover(root: Path) -> Path:
    """A project `rover` with the round robot and the node `avoid`."""
    assert kd("new", "rover", "--template", "mobile-robot", cwd=root).returncode == 0
    project = root / "rover"
    (project / "robot.yaml").write_text(DISC_ROVER, encoding="utf-8")
    (project / "nodes").mkdir()
    (project / "nodes" / "avoid.py").write_text(AVOID, encoding="utf-8")
    (project / "main.py").unlink()
    return project


def kd_run(
    project: Path,
    seconds: float,
    *,
    python: str = sys.executable,
    headless: bool = True,
    env: dict[str, str] | None = None,
) -> subprocess.CompletedProcess[str]:
    # --python: use this test environment (where kodora is installed) instead
    # of creating the project's own environment with uv.
    # --headless: no simulator window, unless a test asks for one.
    args = ["run", "--python", python, "--exit-after", str(seconds)]
    if headless:
        args.append("--headless")
    return kd(*args, cwd=project, env=env)


def test_new_then_run_exchanges_messages(tmp_path: Path) -> None:
    created = kd("new", "hello", cwd=tmp_path)
    assert created.returncode == 0, created.stderr

    result = kd_run(tmp_path / "hello", seconds=5)
    assert result.returncode == 0, result.stdout + result.stderr
    out = result.stdout
    assert "[talker  ] published Chatter(text='hello'" in out, out
    assert "[listener] received  Chatter(text='hello'" in out, out
    assert "[talker  ] stopped" in out, out


def test_renamed_topics_connect_nodes_without_changing_their_code(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    robot = project / "robot.yaml"
    rename = "    topics:\n      chatter: robot1/chatter\n"
    text = robot.read_text(encoding="utf-8")
    robot.write_text(text.replace("      rate_hz: 2\n", "      rate_hz: 2\n" + rename))

    # Only the talker is renamed: the listener hears nothing, and is told so.
    out = kd_run(project, seconds=6).stdout
    assert "[talker  ] published" in out, out
    assert "received" not in out, out
    assert "node `listener` listens to /chatter, but nobody publishes it" in out, out

    # Both renamed: they talk again, on the new topic.
    robot.write_text(robot.read_text(encoding="utf-8") + rename)
    out = kd_run(project, seconds=5).stdout
    assert "[listener] received  Chatter(text='hello'" in out, out


POLITE_NODE = """\
from kodora import Node

node = Node("polite")
print(f"says {node.params.get('word', '?')}")
node.spin()
print("goodbye")
"""


def hello_with_polite_node(tmp_path: Path, word: str) -> Path:
    """The hello project, plus a node that says goodbye when it stops."""
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    (project / "nodes" / "polite.py").write_text(POLITE_NODE)
    with (project / "robot.yaml").open("a") as robot:
        robot.write(f"  polite:\n    run: nodes/polite.py\n    params:\n      word: {word}\n")
    return project


def test_nodes_finish_their_work_when_the_robot_stops(tmp_path: Path) -> None:
    project = hello_with_polite_node(tmp_path, "first")
    result = kd_run(project, seconds=3)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert "[polite  ] says first" in out, out
    # `node.spin()` returned: the code after it ran.
    assert "[polite  ] goodbye" in out, out
    assert "[polite  ] stopped" in out, out


class Running:
    """`kd run` (or another `kd` command) in the background, its output read
    line by line."""

    def __init__(
        self, project: Path, args: list[str] | None = None, env: dict[str, str] | None = None
    ) -> None:
        if args is None:
            args = ["run", "--python", sys.executable, "--headless", "--exit-after", "120"]
        self.process = subprocess.Popen(
            [sys.executable, "-m", "kodora", *args],
            cwd=project,
            env={**os.environ, **env} if env else None,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
        )
        self.seen: list[str] = []
        self._lines: queue.Queue[str] = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        assert self.process.stdout is not None
        for line in self.process.stdout:
            self._lines.put(line)

    def wait_for(self, text: str, timeout: float = 30) -> None:
        """Waits for a line containing `text`, after the lines already seen."""
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            try:
                line = self._lines.get(timeout=remaining)
            except queue.Empty:
                break
            self.seen.append(line)
            if text in line:
                return
        raise AssertionError(f"{text!r} not found in:\n{''.join(self.seen)}")


def test_kd_restart_and_kd_stop(tmp_path: Path) -> None:
    project = hello_with_polite_node(tmp_path, "first")
    robot = project / "robot.yaml"
    run = Running(project)
    try:
        run.wait_for("[polite  ] says first")
        endpoint = json.loads((project / ".kodora" / "run.json").read_text())["endpoint"]

        robot.write_text(robot.read_text().replace("word: first", "word: second"))
        restarted = kd("restart", cwd=project)
        assert restarted.returncode == 0, restarted.stderr
        assert "Restarting robot `hello`" in restarted.stdout, restarted.stdout
        # The nodes stop properly, then start again with the new robot.yaml,
        # on the same router.
        run.wait_for("Restarting…")
        run.wait_for("[polite  ] goodbye")
        run.wait_for("restarted · robot `hello` · 3 node(s)")
        run.wait_for("[polite  ] says second")
        run.wait_for("[listener] received")
        info = json.loads((project / ".kodora" / "run.json").read_text())
        assert info["endpoint"] == endpoint

        # robot.yaml has an error: the restart is refused, the robot keeps
        # running.
        robot.write_text("nodes: [\n")
        refused = kd("restart", cwd=project)
        assert refused.returncode == 1
        assert refused.stderr.startswith("error[KD05"), refused.stderr
        assert "The robot keeps running as it was" in refused.stderr, refused.stderr
        run.wait_for("cannot restart")
        run.wait_for("[listener] received")

        stopped = kd("stop", cwd=project)
        assert stopped.returncode == 0, stopped.stderr
        assert "Stopping robot `hello`" in stopped.stdout, stopped.stdout
        run.wait_for("Stopping…")
        run.wait_for("[polite  ] goodbye")
        assert run.process.wait(timeout=15) == 0, "".join(run.seen)
    finally:
        run.process.kill()


def test_crashing_node_is_reported_and_others_keep_running(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    (project / "nodes" / "crasher.py").write_text('raise RuntimeError("boom")\n')
    with (project / "robot.yaml").open("a") as robot:
        robot.write("  crasher:\n    run: nodes/crasher.py\n")

    result = kd_run(project, seconds=4)
    assert result.returncode == 1
    assert "RuntimeError: boom" in result.stderr, result.stderr
    assert "node `crasher` exited with code 1" in result.stdout, result.stdout
    assert "[listener] received" in result.stdout, result.stdout


def test_new_projects_use_the_kodora_of_the_command(tmp_path: Path) -> None:
    # This test environment installs Kodora from its source folder, not
    # from PyPI: new projects use that folder.
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    pyproject = (tmp_path / "hello" / "pyproject.toml").read_text()
    assert "[tool.uv.sources]" in pyproject, pyproject
    source = pyproject.split("kodora = { path = '")[1].split("'")[0]
    assert Path(source).resolve() == Path(__file__).resolve().parents[2], pyproject

    # Unless another one is named.
    wheel = tmp_path / "kodora-0.0.1-py3-none-any.whl"
    wheel.write_bytes(b"")
    assert kd("new", "rover", cwd=tmp_path, env={"KODORA_SOURCE": str(wheel)}).returncode == 0
    assert str(wheel) in (tmp_path / "rover" / "pyproject.toml").read_text()


def test_run_outside_a_project_explains_what_to_do(tmp_path: Path) -> None:
    result = kd("run", cwd=tmp_path)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0501]"), result.stderr
    assert "kd new" in result.stderr


def test_doctor_in_a_new_project(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    result = kd("doctor", cwd=tmp_path / "hello")
    out = result.stdout
    assert "robot.yaml: robot `hello`, 2 node(s)" in out, out
    assert "local messaging works" in out, out
    # The environment is created by the first `kd run`: only a warning.
    assert "not created yet" in out, out
    assert "the robot is not running (while `kd run` runs, `kd doctor` also checks" in out, out


@pytest.mark.skipif(sys.platform == "win32", reason="sends SIGINT to a process group")
def test_ctrl_c_stops_every_node(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    # A node that quits at once on Ctrl+C, before kd run looks at its nodes
    # again: it must still be reported as stopped, not as exited.
    (project / "nodes" / "quick.py").write_text(
        "import os, signal, time\n"
        "signal.signal(signal.SIGINT, lambda *_: os._exit(0))\n"
        "while True:\n"
        "    time.sleep(1)\n"
    )
    with (project / "robot.yaml").open("a") as robot:
        robot.write("  quick:\n    run: nodes/quick.py\n")
    # A new session (process group) so that SIGINT reaches kd run and its
    # nodes together, like Ctrl+C in a terminal, without reaching pytest.
    process = subprocess.Popen(
        [sys.executable, "-m", "kodora", "run", "--python", sys.executable],
        cwd=project,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        start_new_session=True,
    )
    try:
        assert process.stdout is not None
        lines = []
        for line in process.stdout:
            lines.append(line)
            if "[listener] received" in line:
                break
        os.killpg(process.pid, signal.SIGINT)
        rest, errors = process.communicate(timeout=15)
    finally:
        process.kill()
    out = "".join(lines) + rest
    assert process.returncode == 0, out + errors
    assert "Stopping…" in out, out
    assert "[talker  ] stopped" in out, out
    assert "[listener] stopped" in out, out
    assert "[quick   ] stopped" in out, out
    assert "exited" not in out, out


def process_is_running(pid: int) -> bool:
    if sys.platform == "win32":
        import ctypes

        kernel32 = ctypes.windll.kernel32
        handle = kernel32.OpenProcess(0x00100000, False, pid)  # SYNCHRONIZE
        if not handle:
            return False
        try:
            return kernel32.WaitForSingleObject(handle, 0) == 0x102  # WAIT_TIMEOUT
        finally:
            kernel32.CloseHandle(handle)
    try:
        stat = Path(f"/proc/{pid}/stat").read_text()
    except (FileNotFoundError, ProcessLookupError):
        # Gone, or ending while we read (ProcessLookupError).
        return False
    # A zombie (state Z) has ended; it only waits to be collected.
    return stat.rsplit(")", 1)[1].split()[0] != "Z"


@pytest.mark.skipif(sys.platform not in ("win32", "linux"), reason="Windows and Linux only")
def test_nodes_end_when_kd_run_is_killed(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    (project / "nodes" / "sleeper.py").write_text(
        "import os\nimport time\n\n"
        "with open('pid.txt.tmp', 'w') as f:\n"
        "    f.write(str(os.getpid()))\n"
        "os.replace('pid.txt.tmp', 'pid.txt')\n"
        "time.sleep(600)\n"
    )
    with (project / "robot.yaml").open("a") as robot:
        robot.write("  sleeper:\n    run: nodes/sleeper.py\n")
    run = subprocess.Popen(
        [sys.executable, "-m", "kodora", "run", "--python", sys.executable]
        + ["--exit-after", "120"],
        cwd=project,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    pid_file = project / "pid.txt"
    deadline = time.monotonic() + 30
    while not pid_file.exists() and time.monotonic() < deadline:
        time.sleep(0.1)
    pid = int(pid_file.read_text())
    assert process_is_running(pid)

    # As with the Task Manager or `kill -9`: no chance to clean up.
    run.kill()
    run.wait()
    deadline = time.monotonic() + 10
    while process_is_running(pid) and time.monotonic() < deadline:
        time.sleep(0.1)
    assert not process_is_running(pid), "the node kept running after kd run was killed"
