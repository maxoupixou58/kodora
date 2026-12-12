"""Lets the speed commands through, but stops the robot when an obstacle is
too close in the direction it drives.

Put it between a node and the robot: the node publishes on cmd_vel/in, and
safety_stop publishes on cmd_vel (in the app, draw a wire from the node to
cmd_vel/in).
"""

import math

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("safety_stop")
cmd = node.publisher("cmd_vel", Twist)
node.param("stop_distance", 0.35)  # m

# The closest obstacles in front and behind, from the last scan.
front = math.inf
behind = math.inf
stopped = False


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    global front, behind
    front = min(scan.ranges_between(-0.6, 0.6), default=math.inf)
    back = scan.ranges_between(-math.pi, -math.pi + 0.6) + scan.ranges_between(
        math.pi - 0.6, math.pi
    )
    behind = min(back, default=math.inf)


@node.subscribe("cmd_vel/in")
def on_command(wanted: Twist) -> None:
    global stopped
    forward = wanted.linear.x
    limit = node.params["stop_distance"]
    blocked = (forward > 0 and front < limit) or (forward < 0 and behind < limit)
    if blocked:
        # Turning on the spot is still allowed: it lets the robot get away.
        cmd.publish(Twist.drive(0.0, wanted.angular.z))
        if not stopped:
            print(f"stopped: obstacle at {min(front, behind):.2f} m")
    else:
        cmd.publish(wanted)
    stopped = blocked


node.spin()
