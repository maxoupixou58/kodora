"""`Robot`: a node with one handle per part of robot.yaml."""

import math
import time
from pathlib import Path

import pytest
from test_cli import kd, kd_run

from kodora import Node, PartError, Robot, RobotError
from kodora.msgs import Float64, JointState, LaserScan, Odometry, Pose, Twist


def spin_until(nodes: list[Node], condition, timeout: float = 10.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        for node in nodes:
            node.spin_once(0.02)


@pytest.fixture
def rover(tmp_path: Path) -> Path:
    assert kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path).returncode == 0
    return tmp_path / "rover"


def test_each_part_is_a_handle(router, rover: Path) -> None:
    robot = Robot(folder=rover, endpoint=router.endpoint)
    assert robot.name == "main"
    assert list(robot.parts) == [
        "base",
        "motor_left",
        "motor_right",
        "wheel_left",
        "wheel_right",
        "caster",
        "lidar",
        "pi",
        "driver",
        "battery",
        "regulator",
    ]
    assert robot.lidar.part == "rplidar-a1"
    assert robot.lidar.kind == "lidar"
    assert robot.pi.kind == "computer"
    assert robot.base.max_speed == pytest.approx(0.33, abs=0.01)
    assert robot.lidar.max_speed is None
    # Before the first message.
    assert robot.lidar.scan is None
    assert robot.lidar.closest() == math.inf
    assert robot.base.pose is None


def test_mistakes_say_which_part_can(router, rover: Path) -> None:
    robot = Robot(folder=rover, endpoint=router.endpoint)
    with pytest.raises(PartError, match=r"did you mean `robot\.lidar`\?") as err:
        robot.lidr  # noqa: B018
    assert err.value.code == "KD1213"
    assert not hasattr(robot, "camera")
    with pytest.raises(PartError, match=r"`robot\.base` drives the robot") as err:
        robot.pi.drive(0.2)
    assert err.value.code == "KD1212"
    with pytest.raises(PartError, match=r"`robot\.lidar` is a lidar"):
        robot.base.closest()


def test_a_robot_needs_parts(tmp_path: Path) -> None:
    assert kd("new", "blank", "--template", "empty", cwd=tmp_path).returncode == 0
    with pytest.raises(RobotError, match="has no `parts:`") as err:
        Robot(folder=tmp_path / "blank", endpoint="tcp/127.0.0.1:1")
    assert err.value.code == "KD1211"


def test_the_robot_reads_its_sensors_and_drives(router, rover: Path) -> None:
    robot = Robot(folder=rover, endpoint=router.endpoint)
    parts = Node("parts", endpoint=router.endpoint)
    commands: list[Twist] = []
    parts.subscriber("cmd_vel", Twist, commands.append)
    scan = parts.publisher("scan", LaserScan)
    odom = parts.publisher("odom", Odometry)
    # The robot listens once asked.
    assert robot.lidar.scan is None
    assert robot.base.odom is None
    # Ahead: 2 m; on the left: 0.4 m; behind: 0.3 m.
    angles = [math.radians(a) for a in range(-180, 180, 10)]
    ranges = [2.0 if abs(a) < 1.0 else 0.4 if a > 0 else 0.3 for a in angles]
    turn = LaserScan(angle_min=angles[0], angle_max=angles[-1], range_max=12.0, ranges=ranges)

    def heard() -> bool:
        scan.publish(turn)
        odom.publish(Odometry(pose=Pose.planar(1.5, -0.5, 0.25)))
        return robot.lidar.scan is not None and robot.base.pose is not None

    spin_until([robot, parts], heard)
    assert robot.lidar.closest(60) == 2.0
    assert robot.lidar.closest() == 0.3
    assert robot.lidar.closest(60, towards=90) == 0.4
    assert robot.lidar.closest(20, towards=180) == 0.3
    assert robot.lidar.distance(90) == 0.4
    assert robot.lidar.distance(0) == 2.0
    pose = robot.base.pose
    assert (pose.x, pose.y, pose.yaw) == (1.5, -0.5, 0.25)

    def driven() -> bool:
        robot.base.drive(0.2, 0.5)
        return bool(commands)

    spin_until([robot, parts], driven)
    assert (commands[-1].linear.x, commands[-1].angular.z) == (0.2, 0.5)
    robot.base.stop()
    spin_until([robot, parts], lambda: commands[-1].linear.x == 0.0)


def test_a_typo_in_main_py_is_explained_when_the_robot_runs(rover: Path) -> None:
    main = rover / "main.py"
    main.write_text(main.read_text().replace("robot.lidar.", "robot.lidr."))
    result = kd_run(rover, seconds=10)
    out = result.stdout + result.stderr
    assert "KD1213" in out and "did you mean `robot.lidar`?" in out, out


@pytest.fixture
def arm(tmp_path: Path) -> Path:
    assert kd("new", "arm", "--template", "robot-arm", cwd=tmp_path).returncode == 0
    return tmp_path / "arm"


def test_a_servo_is_turned_by_its_angle(router, arm: Path) -> None:
    robot = Robot(folder=arm, endpoint=router.endpoint)
    assert robot.shoulder.kind == "servo"
    assert (robot.shoulder.min_angle, robot.shoulder.max_angle) == (-90.0, 90.0)
    assert robot.plate.min_angle is None
    parts = Node("parts", endpoint=router.endpoint)
    asked: list[Float64] = []
    parts.subscriber("shoulder/angle", Float64, asked.append)
    states = parts.publisher("joint_states", JointState)
    # Before the first measure.
    assert robot.shoulder.angle is None
    assert robot.shoulder.asked is None

    def turned() -> bool:
        robot.shoulder.angle = 45
        return bool(asked)

    spin_until([robot, parts], turned)
    assert asked[-1].data == pytest.approx(math.radians(45))
    assert robot.shoulder.asked == 45.0

    def measured() -> bool:
        states.publish(JointState(name=["shoulder", "elbow"], position=[0.5, -0.25]))
        return robot.shoulder.angle is not None

    spin_until([robot, parts], measured)
    assert robot.shoulder.angle == pytest.approx(math.degrees(0.5))
    assert robot.elbow.angle == pytest.approx(math.degrees(-0.25))
    with pytest.raises(PartError, match=r"`robot\.shoulder` is a servo"):
        robot.plate.angle = 10


def test_the_arm_moves_when_the_robot_runs(arm: Path) -> None:
    result = kd_run(arm, seconds=8)
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    assert "the robot stays where it is" in out, out
    # main.py reads back the angles the simulator turned its servos to.
    assert "[main] shoulder at " in out, out


def test_distance_sensors_and_an_imu_measure_when_the_robot_runs(rover: Path) -> None:
    robot_yaml = rover / "robot.yaml"
    sensors = (
        "  sonar:       { part: hc-sr04, at: [0.09, 0, 0], power: regulator, port: pi.gpio }\n"
        "  imu:         { part: mpu-6050, power: regulator, port: pi.i2c }\n"
    )
    robot_yaml.write_text(robot_yaml.read_text().replace("nodes:\n", sensors + "nodes:\n", 1))
    (rover / "main.py").write_text(
        "from kodora import Robot\n"
        "\n"
        "robot = Robot()\n"
        "\n"
        "\n"
        "@robot.every(seconds=1.0)\n"
        "def report() -> None:\n"
        "    heading = robot.imu.heading\n"
        "    if heading is not None:\n"
        "        print(f'sonar {robot.sonar.range:.2f} m, heading {heading:.0f} deg')\n"
        "\n"
        "\n"
        "robot.spin()\n"
    )
    result = kd_run(rover, seconds=8)
    out = result.stdout + result.stderr
    assert result.returncode == 0, out
    # The room's start: the robot heads 0.6 rad (34 degrees).
    assert "heading 34 deg" in out, out
    assert "[main] sonar " in out, out
