"""Standard messages, used by the simulator and, on a real robot, by drivers.

::

    from kodora.msgs import LaserScan, Twist

Units are meters, seconds and radians. On a ground robot, x points forward,
y to the left and z up; angles are positive to the left (counter-clockwise).

These messages are simpler than their ROS 2 counterparts: no header, and
orientations as roll, pitch and yaw instead of quaternions.
"""

from __future__ import annotations

import math
from dataclasses import field

from kodora._msg import msg

__all__ = [
    "Empty",
    "Float64",
    "Imu",
    "JointState",
    "LaserScan",
    "Odometry",
    "Pose",
    "Range",
    "Twist",
    "Vector3",
]


@msg
class Empty:
    """A message without fields: the request or the answer of a service that
    needs nothing (for example ``sim/reset``)."""


@msg
class Vector3:
    """A vector in 3D: a position, a speed or angles."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@msg
class Twist:
    """A speed: ``linear`` in m/s and ``angular`` in rad/s.

    For a ground robot, use :meth:`Twist.drive`.
    """

    linear: Vector3 = field(default_factory=Vector3)
    angular: Vector3 = field(default_factory=Vector3)

    @classmethod
    def drive(cls, speed: float, turn: float = 0.0) -> Twist:
        """Drive forward at ``speed`` m/s while turning left at ``turn`` rad/s.

        Negative values go backward or turn right. ``Twist.drive(0, 0)`` stops.
        """
        return cls(linear=Vector3(x=speed), angular=Vector3(z=turn))


@msg
class Pose:
    """A position (meters) and an orientation (roll, pitch, yaw in radians,
    stored in ``orientation.x``, ``.y`` and ``.z``)."""

    position: Vector3 = field(default_factory=Vector3)
    orientation: Vector3 = field(default_factory=Vector3)

    @classmethod
    def planar(cls, x: float, y: float, yaw: float = 0.0) -> Pose:
        """A pose on the ground: position ``(x, y)`` and heading ``yaw``."""
        return cls(position=Vector3(x=x, y=y), orientation=Vector3(z=yaw))

    @property
    def x(self) -> float:
        return self.position.x

    @property
    def y(self) -> float:
        return self.position.y

    @property
    def yaw(self) -> float:
        """The heading, in radians (0 = along x, positive = to the left)."""
        return self.orientation.z


@msg
class Odometry:
    """Where the robot thinks it is (``pose``) and how fast it moves
    (``twist``), measured by its wheels: it drifts over time."""

    pose: Pose = field(default_factory=Pose)
    twist: Twist = field(default_factory=Twist)


@msg
class LaserScan:
    """One turn of a laser scanner (lidar).

    ``ranges[i]`` is the distance in meters seen at angle ``angle(i)``:
    0 is straight ahead, positive angles are to the left. ``math.inf`` means
    that nothing was seen within ``range_max``.
    """

    angle_min: float = 0.0
    angle_max: float = 0.0
    range_min: float = 0.0
    range_max: float = 0.0
    ranges: list[float] = field(default_factory=list)

    def angle(self, index: int) -> float:
        """The angle, in radians, of the measure ``ranges[index]``."""
        if len(self.ranges) < 2:
            return self.angle_min
        step = (self.angle_max - self.angle_min) / (len(self.ranges) - 1)
        return self.angle_min + index * step

    def angles(self) -> list[float]:
        """The angle of every measure, in the order of ``ranges``."""
        return [self.angle(i) for i in range(len(self.ranges))]

    def ranges_between(self, start: float, end: float) -> list[float]:
        """The distances seen between the angles ``start`` and ``end`` (radians).

        Example: ``min(scan.ranges_between(-0.4, 0.4))`` is the distance to
        the closest obstacle in front, within about ±23°.
        """
        if start > end:
            raise ValueError(
                f"ranges_between({start}, {end}): `start` must be smaller than `end` "
                "(angles are in radians, positive to the left)"
            )
        return [r for a, r in zip(self.angles(), self.ranges, strict=True) if start <= a <= end]

    def __repr__(self) -> str:
        finite = [r for r in self.ranges if math.isfinite(r)]
        closest = f", closest {min(finite):.2f} m" if finite else ""
        return (
            f"LaserScan(angle_min={self.angle_min:.2f}, angle_max={self.angle_max:.2f}, "
            f"range_min={self.range_min}, range_max={self.range_max}, "
            f"ranges=[{len(self.ranges)} values{closest}])"
        )


@msg
class Float64:
    """A number: the angle asked of a servo (radians), for example."""

    data: float = 0.0


@msg
class JointState:
    """Where the joints of a robot are: ``position[i]`` is the angle of the
    joint ``name[i]`` in radians (its servos, for example)."""

    name: list[str] = field(default_factory=list)
    position: list[float] = field(default_factory=list)

    def angle(self, joint: str) -> float | None:
        """The angle of ``joint`` in radians, ``None`` if it is not there."""
        for name, position in zip(self.name, self.position, strict=False):
            if name == joint:
                return position
        return None


@msg
class Range:
    """What a distance sensor sees (ultrasonic, infrared, time of flight):
    the distance in meters to the closest thing in its cone of
    ``field_of_view`` radians. ``math.inf`` means nothing within
    ``max_range``."""

    field_of_view: float = 0.0
    min_range: float = 0.0
    max_range: float = 0.0
    range: float = 0.0


@msg
class Imu:
    """What an inertial measurement unit (IMU) measures: its orientation as
    roll, pitch and yaw (radians, in ``orientation.x``, ``.y`` and ``.z``),
    how fast it turns (``angular_velocity``, rad/s) and its acceleration
    (``linear_acceleration``, m/s², without gravity)."""

    orientation: Vector3 = field(default_factory=Vector3)
    angular_velocity: Vector3 = field(default_factory=Vector3)
    linear_acceleration: Vector3 = field(default_factory=Vector3)
