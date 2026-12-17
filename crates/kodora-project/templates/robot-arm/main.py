"""Moves the arm: the shoulder and the elbow sweep, the wrist nods."""

import math
import time

from kodora import Robot

# One handle per part of robot.yaml: robot.shoulder, robot.elbow...
robot = Robot()
# A parameter, set in robot.yaml. Change it while the robot runs, for
# example: kd param set main.period 3
robot.param("period", 6.0)  # s
start = time.monotonic()


@robot.every(seconds=0.1)
def move() -> None:
    phase = 2 * math.pi * (time.monotonic() - start) / robot.params["period"]
    # Angles in degrees, 0 in the middle of each servo's travel. Each servo
    # gets there at its own speed.
    robot.shoulder.angle = 60 * math.sin(phase)
    robot.elbow.angle = 70 * math.sin(2 * phase)
    robot.wrist.angle = 40 * math.cos(phase)


@robot.every(seconds=2.0)
def report() -> None:
    # Where the servos really are.
    shoulder, elbow = robot.shoulder.angle, robot.elbow.angle
    if shoulder is not None and elbow is not None:
        print(f"shoulder at {shoulder:.0f}°, elbow at {elbow:.0f}°")


robot.spin()
