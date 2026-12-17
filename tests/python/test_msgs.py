"""The standard messages of kodora.msgs."""

import math

import pytest

from kodora import _core
from kodora._msg import schema_of
from kodora.msgs import (
    Empty,
    Float64,
    Imu,
    JointState,
    LaserScan,
    Odometry,
    Pose,
    Range,
    Twist,
    Vector3,
)

STANDARD = [Empty, Vector3, Twist, Pose, Odometry, LaserScan, Float64, JointState, Range, Imu]


def test_python_and_rust_define_the_same_messages() -> None:
    # The simulator publishes these messages from Rust: a different field
    # name, type or order would make every Python subscriber fail.
    rust = _core.standard_fingerprints()
    python = {cls.__name__: schema_of(cls).fingerprint for cls in STANDARD}
    assert python == rust


@pytest.mark.parametrize("cls", STANDARD)
def test_default_message_survives_encoding(cls: type) -> None:
    schema = schema_of(cls)
    message = cls()
    assert schema.decode(schema.encode(message)) == message


def test_drive_builds_a_ground_robot_command() -> None:
    cmd = Twist.drive(0.3, -1.0)
    assert cmd.linear == Vector3(x=0.3)
    assert cmd.angular == Vector3(z=-1.0)
    assert Twist.drive(1) == Twist(linear=Vector3(x=1))


def test_planar_pose_shortcuts() -> None:
    pose = Pose.planar(1.5, -2.0, 0.25)
    assert (pose.x, pose.y, pose.yaw) == (1.5, -2.0, 0.25)
    odom = schema_of(Odometry).decode(schema_of(Odometry).encode(Odometry(pose=pose)))
    assert odom.pose.yaw == 0.25


def scan() -> LaserScan:
    return LaserScan(
        angle_min=-1.0,
        angle_max=1.0,
        range_min=0.05,
        range_max=6.0,
        ranges=[3.0, 2.0, 1.0, math.inf, 5.0],
    )


def test_scan_angles() -> None:
    assert scan().angles() == [-1.0, -0.5, 0.0, 0.5, 1.0]


def test_ranges_between() -> None:
    assert scan().ranges_between(-0.6, 0.6) == [2.0, 1.0, math.inf]
    assert min(scan().ranges_between(-0.1, 0.1)) == 1.0
    with pytest.raises(ValueError, match="must be smaller"):
        scan().ranges_between(0.5, -0.5)


def test_scan_repr_stays_short() -> None:
    text = repr(scan())
    assert "[5 values, closest 1.00 m]" in text
    assert "3.0" not in text


def test_joint_state_gives_the_angle_of_a_joint() -> None:
    state = JointState(name=["shoulder", "elbow"], position=[0.5, -1.0])
    assert state.angle("elbow") == -1.0
    assert state.angle("wrist") is None
