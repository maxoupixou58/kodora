"""Publishes a Chatter message on the `chatter` topic, `rate_hz` times per second."""

from messages import Chatter

from kodora import Node

node = Node("talker")
pub = node.publisher("chatter", Chatter)
count = 0


@node.every(seconds=1 / node.params.get("rate_hz", 1))
def tick() -> None:
    global count
    count += 1
    message = Chatter(text="hello", count=count)
    pub.publish(message)
    print(f"published {message}")


node.spin()
