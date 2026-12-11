"""End-to-end tests of the app (`kd app`, and `kodora-app` without a
terminal): its home screen, and the robots it runs.

Clicks are not simulated: ▶ Start is `--start` here, and ■ Stop and
↻ Restart send the same requests as `kd stop` and `kd restart`, used here.
The tests that open the window need a screen (KODORA_TEST_WINDOW=1).
"""

import json
import sys
import time
from collections import Counter
from pathlib import Path

from test_cli import Running, kd
from test_view import needs_screen, png_colors

# The fill of the main button (crates/kodora-view/src/style.rs).
ACCENT = bytes((40, 100, 170))


def settings(tmp_path: Path) -> dict[str, str]:
    """Keeps the app's settings (the recent projects) in the test folder."""
    folder = str(tmp_path / "settings")
    return {"APPDATA": folder, "XDG_CONFIG_HOME": folder}


def recent_projects(tmp_path: Path) -> list[Path]:
    saved = json.loads((tmp_path / "settings" / "kodora" / "recent.json").read_text())
    return [Path(project).resolve() for project in saved["projects"]]


def test_the_app_opens_only_robot_projects(tmp_path: Path) -> None:
    result = kd("app", str(tmp_path), cwd=tmp_path, env=settings(tmp_path))
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0501]: no `robot.yaml` in"), result.stderr


@needs_screen
def test_the_home_screen(tmp_path: Path) -> None:
    shot = tmp_path / "home.png"
    result = kd(
        "app", "--screenshot", str(shot), "--exit-after", "3", cwd=tmp_path, env=settings(tmp_path)
    )
    assert result.returncode == 0, result.stdout + result.stderr
    width, height, colors = png_colors(shot.read_bytes())
    assert (width, height) == (960, 720)
    # The "Create the project" button.
    assert colors[ACCENT] > 2_000, colors[ACCENT]


def app(tmp_path: Path, project: Path, seconds: float) -> Running:
    """The app on `project`, which starts its robot at once."""
    args = ["app", str(project), "--start", "--python", sys.executable]
    return Running(tmp_path, [*args, "--exit-after", str(seconds)], env=settings(tmp_path))


@needs_screen
def test_closing_the_app_stops_its_robot(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    running = app(tmp_path, project, seconds=8)
    # The app shows the output of `kd run` in its Logs tab, and prints it.
    running.wait_for("[talker  ] published")
    running.wait_for("Stopping…")
    running.wait_for("[talker  ] stopped")
    assert running.process.wait(timeout=30) == 0, "".join(running.seen)
    assert not (project / ".kodora" / "run.json").exists()
    assert recent_projects(tmp_path) == [project.resolve()]


@needs_screen
def test_the_app_follows_its_robot(tmp_path: Path) -> None:
    assert kd("new", "hello", cwd=tmp_path).returncode == 0
    project = tmp_path / "hello"
    running = app(tmp_path, project, seconds=60)
    try:
        running.wait_for("[listener] received")
        restarted = kd("restart", cwd=project)
        assert restarted.returncode == 0, restarted.stdout + restarted.stderr
        running.wait_for("restarted")
        running.wait_for("[listener] received")

        stopped = kd("stop", cwd=project)
        assert stopped.returncode == 0, stopped.stdout + stopped.stderr
        running.wait_for("[talker  ] stopped")
        # The robot stopped; the app stays open, ready to start it again.
        time.sleep(2)
        assert running.process.poll() is None, "".join(running.seen)
    finally:
        running.process.terminate()
        running.process.wait(timeout=30)


def reddish(colors: Counter[bytes]) -> int:
    """How many pixels have the color of errors (crates/kodora-view/src/style.rs),
    or nearly: text is anti-aliased."""
    return sum(
        count
        for (r, g, b), count in colors.items()
        if r >= 200 and g <= 150 and b <= 150 and r - g >= 80
    )


@needs_screen
def test_the_code_tab_shows_a_syntax_error_at_its_line(tmp_path: Path) -> None:
    assert kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path).returncode == 0
    project = tmp_path / "rover"
    avoid = project / "nodes" / "avoid.py"
    code = avoid.read_text(encoding="utf-8")

    def shot(name: str) -> Counter[bytes]:
        path = tmp_path / f"{name}.png"
        args = ["--file", "nodes/avoid.py:20", "--screenshot", str(path), "--exit-after", "5"]
        result = kd("app", str(project), *args, cwd=tmp_path, env=settings(tmp_path))
        assert result.returncode == 0, result.stdout + result.stderr
        width, height, colors = png_colors(path.read_bytes())
        assert (width, height) == (960, 720)
        return colors

    # Checked by Python when opened: no error, nothing red.
    fine = reddish(shot("code"))
    assert fine < 50, fine

    # A parenthesis left open: the error shows at its line, in red (the line
    # number, a mark, the message), and the file is left as it is.
    broken = code.replace(
        "cmd.publish(Twist.drive(0.0, 1.0))", "cmd.publish(Twist.drive(0.0, 1.0)", 1
    )
    assert broken != code
    avoid.write_text(broken, encoding="utf-8")
    errors = reddish(shot("code-error"))
    assert errors > 300, errors
    assert avoid.read_text(encoding="utf-8") == broken
