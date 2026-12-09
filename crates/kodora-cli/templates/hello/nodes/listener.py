"""Prints every Chatter message received on the `chatter` topic."""

from messages import Chatter

from kodora import Node

node = Node("listener")


@node.subscribe("chatter")
def on_chatter(message: Chatter) -> None:
    print(f"received  {message}")


node.spin()
