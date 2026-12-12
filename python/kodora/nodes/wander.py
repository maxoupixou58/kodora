"""Explores at random: drives ahead, and turns a random way in front of
obstacles."""

import random
import time

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("wander")
cmd = node.publisher("cmd_vel", Twist)
node.param("speed", 0.3)  # m/s
node.param("safe_distance", 0.5)  # m

# While turning: the turn speed (rad/s) and until when.
turning = 0.0
turn_until = 0.0


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    global turning, turn_until
    now = time.monotonic()
    if now < turn_until:
        cmd.publish(Twist.drive(0.0, turning))
        return
    front = min(scan.ranges_between(-0.5, 0.5))
    if front < node.params["safe_distance"]:
        # Turn left or right, for 0.5 to 2 seconds.
        turning = random.choice((-1.0, 1.0))
        turn_until = now + random.uniform(0.5, 2.0)
        cmd.publish(Twist.drive(0.0, turning))
    else:
        # Ahead, with a slight random curve.
        cmd.publish(Twist.drive(node.params["speed"], random.uniform(-0.3, 0.3)))


node.spin()
