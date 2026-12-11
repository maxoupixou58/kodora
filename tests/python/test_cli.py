"""End-to-end tests of the `kd` command: kd new, then kd run."""

import os
import signal
import subprocess
import sys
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
