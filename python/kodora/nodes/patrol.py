"""Visits a list of points of the world, one after the other, in a loop.

It does not avoid obstacles: choose points with a clear path between them,
or add safety_stop to stop in front of obstacles.
"""

import math

from kodora import Node
from kodora.msgs import Odometry, Twist

node = Node("patrol")
cmd = node.publisher("cmd_vel", Twist)
# [x, y] in meters; these go around the room of the mobile robot template.
node.param("points", [[1.8, 1.2], [5.0, 1.2], [4.6, 3.0], [3.4, 3.8], [2.0, 3.2]])
node.param("speed", 0.3)  # m/s
node.param("tolerance", 0.15)  # m: close enough

target = 0


@node.subscribe("odom")
def on_odom(odom: Odometry) -> None:
    global target
    points = node.params["points"]
    if not points:
        cmd.publish(Twist.drive(0.0, 0.0))
        return
    target %= len(points)
    x, y = points[target]
    dx, dy = x - odom.pose.x, y - odom.pose.y
    distance = math.hypot(dx, dy)
    if distance < node.params["tolerance"]:
        print(f"reached point {target + 1} of {len(points)}: ({x}, {y})")
        target += 1
        return
    error = math.atan2(dy, dx) - odom.pose.yaw
    error = math.atan2(math.sin(error), math.cos(error))
    turn = max(-1.5, min(1.5, 2.0 * error))
    speed = min(node.params["speed"], distance) if abs(error) < 0.5 else 0.0
    cmd.publish(Twist.drive(speed, turn))


node.spin()
