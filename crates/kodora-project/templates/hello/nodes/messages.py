"""Messages shared by the nodes of this robot.

Define each message once, here, and import it in every node that uses it:
publishers and subscribers must use the same definition.
"""

from kodora import msg


@msg
class Chatter:
    text: str
    count: int
