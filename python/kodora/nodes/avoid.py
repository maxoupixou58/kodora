"""Drives the robot straight ahead, and turns away from what the lidar sees."""

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("avoid")
cmd = node.publisher("cmd_vel", Twist)
node.param("speed", 0.3)  # m/s
node.param("safe_distance", 0.5)  # m
node.param("turn_speed", 1.0)  # rad/s


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    # The closest obstacle in front: angles in radians, 0.5 rad is about 30°.
    front = min(scan.ranges_between(-0.5, 0.5))
    if front < node.params["safe_distance"]:
        cmd.publish(Twist.drive(0.0, node.params["turn_speed"]))  # turn left on the spot
    else:
        cmd.publish(Twist.drive(node.params["speed"], 0.0))  # go straight


node.spin()
