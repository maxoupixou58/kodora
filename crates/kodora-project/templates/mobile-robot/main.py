"""Drives the robot straight ahead, and turns away from what the lidar sees."""

from kodora import Robot

# One handle per part of robot.yaml: robot.lidar, robot.base...
robot = Robot()
# Parameters, set in robot.yaml. Change them while the robot runs, for
# example: kd param set main.speed 0.5
robot.param("speed", 0.3)  # m/s
robot.param("safe_distance", 0.5)  # m


@robot.every(seconds=0.1)
def drive() -> None:
    # The closest obstacle in front of the lidar, within 60 degrees.
    if robot.lidar.closest(60) < robot.params["safe_distance"]:
        robot.base.drive(0.0, 1.0)  # turn left on the spot (1 rad/s)
    else:
        robot.base.drive(robot.params["speed"])  # go straight


robot.spin()
