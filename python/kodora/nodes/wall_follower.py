"""Follows a wall on one side of the robot, at a chosen distance."""

from kodora import Node
from kodora.msgs import LaserScan, Twist

node = Node("wall_follower")
cmd = node.publisher("cmd_vel", Twist)
node.param("side", "right")  # "left" or "right"
node.param("distance", 0.5)  # m, from the wall
node.param("speed", 0.25)  # m/s

warned = False


@node.subscribe("scan")
def on_scan(scan: LaserScan) -> None:
    global warned
    side = node.params["side"]
    if side not in ("left", "right") and not warned:
        print(f'side is "{side}": it must be "left" or "right" (using "right")')
        warned = True
    # Angles are positive to the left: the wall is around +90° or -90°.
    sign = 1.0 if side == "left" else -1.0
    wanted = node.params["distance"]
    front = min(scan.ranges_between(-0.4, 0.4))
    # The wall beside the robot, and a bit ahead of it (to see corners).
    beside = min(scan.ranges_between(*sorted((sign * 1.2, sign * 1.9))))
    ahead = min(scan.ranges_between(*sorted((sign * 0.5, sign * 1.2))))
    wall = min(beside, ahead * 0.8)

    if front < wanted:
        # Something in front: turn away from the wall, on the spot.
        cmd.publish(Twist.drive(0.0, -sign * 1.0))
    elif wall > 3 * wanted:
        # No wall nearby: drive on, turning slowly towards its side.
        cmd.publish(Twist.drive(node.params["speed"], sign * 0.4))
    else:
        # Too far from the wall: turn towards it; too close: away from it.
        error = wall - wanted
        turn = max(-1.0, min(1.0, sign * 2.0 * error))
        cmd.publish(Twist.drive(node.params["speed"], turn))


node.spin()
