"""The ``Robot`` class: a node with one handle per part of ``robot.yaml``."""

from __future__ import annotations

import difflib
import json
import math
import os
import sys
from typing import Any

from kodora import _core
from kodora._errors import PartError
from kodora._node import Node, Publisher
from kodora.msgs import Float64, Imu, JointState, LaserScan, Odometry, Pose, Range, Twist


class Part:
    """A part of the robot, named as in ``robot.yaml``: ``robot.lidar``.

    What it can do depends on what it is: the part that drives the robot
    (the first one, when the robot has wheels on motors) has
    :meth:`drive`, a lidar has :meth:`closest`. Asking a part for what it
    cannot do raises :class:`PartError`, which says which part can.
    """

    def __init__(self, robot: Robot, description: dict[str, Any]) -> None:
        self._robot = robot
        #: Its name in ``robot.yaml`` (``lidar``).
        self.name: str = description["name"]
        #: Its part in the library (``rplidar-a1``), or its shape (``box``).
        self.part: str = description["part"]
        #: What it is: ``lidar``, ``motor``, ``servo``, ``computer``...
        self.kind: str = description["kind"]
        #: The robot's top speed (m/s) and turn (rad/s), on the part that
        #: drives it; ``None`` on the others.
        self.max_speed: float | None = description.get("max_speed")
        self.max_turn: float | None = description.get("max_turn")
        #: How far a servo turns each way (degrees); ``None`` on the others.
        self.min_angle: float | None = description.get("min_angle")
        self.max_angle: float | None = description.get("max_angle")
        self._asked: float | None = None
        self._topics: dict[str, str] = description["topics"]
        self._publishers: dict[str, Publisher[Any]] = {}

    def __repr__(self) -> str:
        return f"<Part {self.name} ({self.part})>"

    # -- topics, used when first needed ----------------------------------------

    def _topic(self, name: str, what: str) -> str:
        topic = self._topics.get(name)
        if topic is None:
            able = [part.name for part in self._robot.parts.values() if name in part._topics]
            hint = (
                f"`robot.{able[0]}` {what}"
                if able
                else f"no part of this robot {what}: add one in the Build tab"
            )
            raise PartError(
                "KD1212",
                f"`robot.{self.name}` is a {self.part} ({self.kind}): it cannot do this.\n"
                f"Fix: {hint}",
            )
        return topic

    def _listen(self, name: str, msg_type: type, what: str) -> Any:
        """The latest message of the topic ``name``; subscribes on first use,
        once for every part that reads the same topic (the servos'
        ``/joint_states``)."""
        topic = self._topic(name, what)
        latest = self._robot._latest
        if topic not in latest:
            latest[topic] = None

            def keep(message: Any) -> None:
                latest[topic] = message

            self._robot.subscriber(topic, msg_type, keep)
        return latest[topic]

    def _publish(self, name: str, msg_type: type, message: Any, what: str) -> None:
        topic = self._topic(name, what)
        publisher = self._publishers.get(name)
        if publisher is None:
            publisher = self._robot.publisher(topic, msg_type)
            self._publishers[name] = publisher
        publisher.publish(message)

    # -- driving ---------------------------------------------------------------

    def drive(self, speed: float, turn: float = 0.0) -> None:
        """Drives the robot forward at ``speed`` m/s while turning left at
        ``turn`` rad/s (negative: backward, to the right).

        The robot stops by itself if it gets no command for half a second,
        so call it again and again, from a timer for example.
        """
        self._publish("cmd_vel", Twist, Twist.drive(speed, turn), "drives the robot")

    def stop(self) -> None:
        """Stops the robot: ``drive(0, 0)``."""
        self.drive(0.0, 0.0)

    @property
    def odom(self) -> Odometry | None:
        """Where the wheels say the robot is (it drifts), or ``None`` before
        the first measure. Only motors with encoders give it."""
        return self._listen("odom", Odometry, "measures where the robot is (motors with encoders)")  # type: ignore[no-any-return]

    @property
    def pose(self) -> Pose | None:
        """The pose of :attr:`odom` (``pose.x``, ``pose.y`` in m, ``pose.yaw``
        in rad), or ``None`` before the first measure."""
        odom = self.odom
        return None if odom is None else odom.pose

    # -- lidar -----------------------------------------------------------------

    @property
    def scan(self) -> LaserScan | None:
        """The lidar's latest turn, or ``None`` before the first one."""
        return self._listen("scan", LaserScan, "is a lidar")  # type: ignore[no-any-return]

    def closest(self, width: float = 360.0, towards: float = 0.0) -> float:
        """The distance (m) to the closest thing the lidar sees in front of
        it, within ``width`` degrees (``closest(60)``: 30° on each side);
        ``towards`` turns where it looks (degrees, positive: to the left,
        ``closest(60, towards=90)`` looks on the left). ``math.inf`` if it
        sees nothing there, or has not turned yet."""
        scan = self.scan
        if scan is None or not scan.ranges:
            return math.inf
        half = math.radians(width) / 2
        middle = math.radians(towards)
        return min(
            (
                distance
                for i, distance in enumerate(scan.ranges)
                if abs(math.remainder(scan.angle(i) - middle, math.tau)) <= half
            ),
            default=math.inf,
        )

    def distance(self, angle: float) -> float:
        """The distance (m) the lidar sees at ``angle`` degrees (0: in front
        of it, positive: to its left); ``math.inf`` if it sees nothing
        there, or has not turned yet."""
        scan = self.scan
        if scan is None or not scan.ranges:
            return math.inf
        wanted = math.remainder(math.radians(angle), math.tau)
        index = min(
            range(len(scan.ranges)),
            key=lambda i: abs(math.remainder(scan.angle(i) - wanted, math.tau)),
        )
        return scan.ranges[index]

    # -- distance sensor --------------------------------------------------------

    @property
    def range(self) -> float:
        """What the distance sensor sees (m): the closest thing in its cone;
        ``math.inf`` when nothing is within its range, or before its first
        measure."""
        measure: Range | None = self._listen("range", Range, "is a distance sensor")
        return math.inf if measure is None else measure.range

    # -- IMU --------------------------------------------------------------------

    @property
    def measure(self) -> Imu | None:
        """The latest measure of the IMU (an ``Imu``), or ``None`` before
        the first one."""
        return self._listen("imu", Imu, "is an IMU")

    @property
    def heading(self) -> float | None:
        """Where the robot heads, from the IMU (degrees, turning left is
        positive), or ``None`` before its first measure."""
        measure = self.measure
        return None if measure is None else math.degrees(measure.orientation.z)

    @property
    def turn(self) -> float | None:
        """How fast the robot turns, from the IMU (rad/s, left is positive),
        or ``None`` before its first measure."""
        measure = self.measure
        return None if measure is None else measure.angular_velocity.z

    # -- servo ------------------------------------------------------------------

    @property
    def angle(self) -> float | None:
        """Where the servo is (degrees, 0: the middle of its travel), or
        ``None`` before the first measure. Set it to turn the servo:
        ``robot.shoulder.angle = 45``; it gets there at its own speed, and
        stops at the end of its travel (:attr:`min_angle`, :attr:`max_angle`).
        """
        state: JointState | None = self._listen("joint_states", JointState, "is a servo")
        if state is None:
            return None
        angle = state.angle(self.name)
        return None if angle is None else math.degrees(angle)

    @angle.setter
    def angle(self, degrees: float) -> None:
        self._publish("angle", Float64, Float64(data=math.radians(degrees)), "is a servo")
        self._asked = float(degrees)

    @property
    def asked(self) -> float | None:
        """The last angle this code asked of the servo (degrees), or ``None``."""
        return self._asked


class Robot(Node):
    """Your robot, with one handle per part of ``robot.yaml``::

        from kodora import Robot

        robot = Robot()

        @robot.every(seconds=0.1)
        def drive():
            if robot.lidar.closest(60) < 0.5:
                robot.base.drive(0.0, 1.0)  # turn left
            else:
                robot.base.drive(0.3)  # go straight

        robot.spin()

    ``robot.lidar`` is the part named ``lidar`` (a :class:`Part`). The robot
    is a :class:`Node` (named ``main`` unless ``robot.yaml`` names it
    otherwise): timers, parameters, topics and services work as on any
    node. Messages go straight from the parts to it, nothing is relayed.

    ``folder`` is the project's folder (the current one by default, as
    ``kd run`` starts nodes there).
    """

    def __init__(
        self,
        name: str | None = None,
        *,
        folder: str | os.PathLike[str] | None = None,
        endpoint: str | None = None,
    ) -> None:
        # The parts first: a robot without parts is reported before the
        # node connects.
        handles = json.loads(_core.robot_parts(os.fspath(folder or os.getcwd())))
        super().__init__(name or "main", endpoint=endpoint)
        # The latest message of each topic a part reads, by topic.
        self._latest: dict[str, Any] = {}
        #: Every part, by its name in ``robot.yaml``.
        self.parts: dict[str, Part] = {}
        for handle in handles:
            part = Part(self, handle)
            self.parts[part.name] = part
            if hasattr(type(self), part.name):
                print(
                    f"note: the part `{part.name}` is `robot.parts[{part.name!r}]`: "
                    f"`robot.{part.name}` is already a method of the robot",
                    file=sys.stderr,
                )

    def __getattr__(self, name: str) -> Part:
        # Called only for what is not an attribute of the robot itself.
        parts: dict[str, Part] = self.__dict__.get("parts", {})
        if name in parts:
            return parts[name]
        if name.startswith("_") or "parts" not in self.__dict__:
            raise AttributeError(name)
        close = difflib.get_close_matches(name, parts, n=1)
        names = ", ".join(parts) or "none"
        hint = f"did you mean `robot.{close[0]}`?" if close else f"its parts are: {names}"
        raise PartError(
            "KD1213",
            f"the robot has no part `{name}` in robot.yaml.\nFix: {hint}",
        )

    def __repr__(self) -> str:
        return f"<Robot {self.name}: {', '.join(self.parts)}>"
