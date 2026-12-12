"""Drives to a point of the world (x, y), with the odometry, then stops.

It does not avoid obstacles: add safety_stop to stop in front of them.
"""

import math

from kodora import Node
from kodora.msgs import Odometry, Twist

node = Node("go_to")
cmd = node.publisher("cmd_vel", Twist)
node.param("x", 3.0)  # m
node.param("y", 4.0)  # m
node.param("speed", 0.3)  # m/s
node.param("tolerance", 0.1)  # m: close enough

arrived = False


@node.subscribe("odom")
def on_odom(odom: Odometry) -> None:
    global arrived
    dx = node.params["x"] - odom.pose.x
    dy = node.params["y"] - odom.pose.y
    distance = math.hypot(dx, dy)
    if distance < node.params["tolerance"]:
        cmd.publish(Twist.drive(0.0, 0.0))
        if not arrived:
            print(f"arrived at ({node.params['x']}, {node.params['y']})")
            arrived = True
        return
    arrived = False
    # The angle to turn: from where the robot faces to where the point is,
    # between -pi and pi.
    error = math.atan2(dy, dx) - odom.pose.yaw
    error = math.atan2(math.sin(error), math.cos(error))
    turn = max(-1.5, min(1.5, 2.0 * error))
    # Turn on the spot first, then drive, slower when close.
    speed = min(node.params["speed"], distance) if abs(error) < 0.5 else 0.0
    cmd.publish(Twist.drive(speed, turn))


node.spin()
