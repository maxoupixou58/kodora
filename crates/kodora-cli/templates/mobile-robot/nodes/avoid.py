"""Drives the robot straight ahead, and turns away from what the lidar sees."""

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("avoid")
cmd = node.publisher("cmd_vel", Twist)
speed = node.params.get("speed", 0.3)  # m/s
safe_distance = node.params.get("safe_distance", 0.5)  # m


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    # The closest obstacle in front: angles in radians, 0.5 rad is about 30°.
    front = min(scan.ranges_between(-0.5, 0.5))
    if front < safe_distance:
        cmd.publish(Twist.drive(0.0, 1.0))  # turn left on the spot (1 rad/s)
    else:
        cmd.publish(Twist.drive(speed, 0.0))  # go straight


node.spin()
