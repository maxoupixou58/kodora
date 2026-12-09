"""End-to-end tests of the `kd` command: kd new, then kd run."""

import subprocess
import sys
from pathlib import Path


def kd(*args: str, cwd: Path, timeout: float = 120) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, "-m", "kodora", *args],
        cwd=cwd,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
        check=False,
    )


def kd_run(project: Path, seconds: float) -> subprocess.CompletedProcess[str]:
    # --python: use this test environment (where kodora is installed) instead
    # of creating the project's own environment with uv.
    return kd("run", "--python", sys.executable, "--exit-after", str(seconds), cwd=project)


def test_new_then_run_exchanges_messages(tmp_path: Path) -> None:
    created = kd("new", "hello", cwd=tmp_path)
    assert created.returncode == 0, created.stderr

    result = kd_run(tmp_path / "hello", seconds=5)
    assert result.returncode == 0, result.stdout + result.stderr
    out = result.stdout
    assert "[talker  ] published Chatter(text='hello'" in out, out
    assert "[listener] received  Chatter(text='hello'" in out, out
    assert "[talker  ] stopped" in out, out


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
