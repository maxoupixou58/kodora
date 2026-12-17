"""End-to-end tests of the simulator started by `kd run`."""

import sys
from pathlib import Path

import pytest
from test_cli import kd, kd_run

WORLD = "size: [3, 4]\nstart: [1, 2, 0]\n"

PROBE = """
from kodora import Node
from kodora.msgs import LaserScan, Pose, Twist

node = Node("probe")
cmd = node.publisher("cmd_vel", Twist)
done = set()


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    if "scan" not in done:
        done.add("scan")
        print(f"front {min(scan.ranges_between(-0.05, 0.05)):.2f} m, {len(scan.ranges)} rays")


@node.subscribe("sim/pose")
def on_pose(pose: Pose) -> None:
    if pose.x > 1.5 and "moved" not in done:
        done.add("moved")
        print("moved forward")


@node.every(seconds=0.1)
def drive() -> None:
    cmd.publish(Twist.drive(0.5))


node.spin()
"""


def project(tmp_path: Path, robot_yaml: str, nodes: dict[str, str]) -> Path:
    (tmp_path / "robot.yaml").write_text(robot_yaml)
    (tmp_path / "world.yaml").write_text(WORLD)
    (tmp_path / "nodes").mkdir()
    for name, code in nodes.items():
        (tmp_path / "nodes" / f"{name}.py").write_text(code)
    return tmp_path


def test_nodes_see_the_world_and_drive_the_robot(tmp_path: Path) -> None:
    robot = project(
        tmp_path,
        "name: rover\nsimulator:\n  world: world.yaml\n  noise: false\n"
        "nodes:\n  probe:\n    run: nodes/probe.py\n",
        {"probe": PROBE},
    )
    result = kd_run(robot, seconds=8)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert "1 node(s) + simulator" in out, out
    assert "[sim  ] world world.yaml (3 × 4 m), robot at (1.0, 2.0), no noise" in out, out
    # The wall in front is 2 m away; the lidar has 180 rays.
    assert "[probe] front 2.00 m, 180 rays" in out, out
    assert "[probe] moved forward" in out, out
    # Driving at 0.5 m/s for a few seconds reaches the wall.
    assert "[sim  ] bump! the robot hit an obstacle" in out, out


PARTS_PROBE = """
import time

from kodora import Node
from kodora.msgs import LaserScan, Odometry, Pose, Twist

node = Node("probe")
cmd = node.publisher("cmd_vel", Twist)
seen = {}


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    if "scan" not in seen:
        seen["scan"] = True
        print(f"scan of {len(scan.ranges)} rays")


@node.subscribe("odom")
def on_odom(odom: Odometry) -> None:
    if "odom" not in seen:
        seen["odom"] = True
        print("odometry received")


@node.subscribe("sim/pose")
def on_pose(pose: Pose) -> None:
    now = time.monotonic()
    if pose.x <= 1.01:
        return  # not moving yet
    start, x = seen.setdefault("start", (now, pose.x))
    if now - start > 1.0 and "speed" not in seen:
        seen["speed"] = True
        print(f"speed {(pose.x - x) / (now - start):.2f} m/s")


@node.every(seconds=0.05)
def drive() -> None:
    cmd.publish(Twist.drive(2.0))  # more than the motors can do


node.spin()
"""


def test_a_robot_made_of_parts_moves_as_its_parts_allow(tmp_path: Path) -> None:
    robot = project(
        tmp_path,
        "name: rover\nparts:\n"
        "  base: { part: chassis-2wd-acrylic }\n"
        "  motor_left: { part: tt-motor-1-48, at: motor_left }\n"
        "  motor_right: { part: tt-motor-1-48, at: motor_right }\n"
        "  wheel_left: { part: wheel-65mm, on: motor_left }\n"
        "  wheel_right: { part: wheel-65mm, on: motor_right }\n"
        "  lidar: { part: ld19, at: [0.03, 0, 0.002] }\n"
        "simulator:\n  world: world.yaml\n  noise: false\n"
        "nodes:\n  probe:\n    run: nodes/probe.py\n",
        {"probe": PARTS_PROBE},
    )
    result = kd_run(robot, seconds=6)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    # The top speed comes from the motors: 250 rpm under 6 V, 65 mm wheels.
    assert "[sim  ] base: top speed 0.85 m/s" in out, out
    assert "250 rpm × π × 0.065 m = 0.85 m/s" in out, out
    # TT motors have no encoders: no odometry.
    assert "its motors (tt-motor-1-48) have no encoders: no /odom" in out, out
    assert "odometry received" not in out, out
    # The LD19: 4500 samples per second, 10 turns per second.
    assert "lidar: LDRobot LD19 lidar on /scan, 10.0 Hz, 450 rays" in out, out
    assert "[probe] scan of 450 rays" in out, out
    # Asked for 2 m/s, the robot goes no faster than its motors.
    speed = float(out.split("[probe] speed ")[1].split(" m/s")[0])
    assert 0.7 < speed < 0.9, out
    # The simulated robot runs, but the real one would need power.
    assert "warning[KD1252]: nothing powers `motor_left`" in out, out
    assert "robot: " in out and " kg, about " in out, out


def test_simulator_alone_runs_until_stopped(tmp_path: Path) -> None:
    robot = project(tmp_path, "name: rover\nsimulator: { world: world.yaml }\n", {})
    result = kd_run(robot, seconds=2)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "0 node(s) + simulator" in result.stdout
    assert "Stopping…" in result.stdout


def test_world_errors_say_how_to_fix(tmp_path: Path) -> None:
    robot = project(tmp_path, "name: rover\nsimulator: { world: world.yaml }\n", {})
    (robot / "world.yaml").write_text("size: [3, 4]\nstart: [0.05, 2]\n")
    result = kd("run", "--python", sys.executable, cwd=robot)
    assert result.returncode == 1
    assert result.stderr.startswith("error[KD0805]: the robot starts inside an obstacle")
    assert "fix: change `start: [x, y, yaw]`" in result.stderr


MOVED = """
from kodora import Node
from kodora.msgs import Pose

node = Node("moved")
start: list[Pose] = []


@node.subscribe("sim/pose")
def on_pose(pose: Pose) -> None:
    if not start:
        start.append(pose)
    elif abs(pose.x - start[0].x) + abs(pose.y - start[0].y) > 1.0 and len(start) == 1:
        start.append(pose)
        print("moved more than 1 m")


node.spin()
"""


@pytest.mark.parametrize("world", ["worlds/room.yaml", "worlds/maze.yaml"])
def test_mobile_robot_template_avoids_obstacles(tmp_path: Path, world: str) -> None:
    assert kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path).returncode == 0
    robot = tmp_path / "rover"
    robot_yaml = (robot / "robot.yaml").read_text().replace("worlds/room.yaml", world)
    (robot / "robot.yaml").write_text(robot_yaml + "  moved:\n    run: moved.py\n")
    (robot / "moved.py").write_text(MOVED)

    result = kd_run(robot, seconds=15)
    out = result.stdout
    assert result.returncode == 0, out + result.stderr
    assert f"[sim  ] world {world} (8 × 6 m)" in out, out
    assert "[moved] moved more than 1 m" in out, out
    assert "bump!" not in out, out
    assert "error" not in out + result.stderr, out + result.stderr
