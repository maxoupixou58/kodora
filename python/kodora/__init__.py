"""Kodora: robotics made simple.

::

    from kodora import Node, msg

    @msg
    class Chatter:
        text: str
        count: int

    node = Node("talker")
    pub = node.publisher("chatter", Chatter)
"""

from kodora._core import __version__
from kodora._errors import (
    KodoraError,
    MessageError,
    ParamError,
    PartError,
    RobotError,
    RouterUnreachableError,
    ServiceError,
    ServiceTimeoutError,
    TopicError,
    TypeMismatchError,
)
from kodora._msg import f32, f64, i8, i16, i32, i64, msg, u8, u16, u32, u64
from kodora._node import Node, Publisher
from kodora._robot import Part, Robot

__all__ = [
    "KodoraError",
    "MessageError",
    "Node",
    "ParamError",
    "Part",
    "PartError",
    "Publisher",
    "Robot",
    "RobotError",
    "RouterUnreachableError",
    "ServiceError",
    "ServiceTimeoutError",
    "TopicError",
    "TypeMismatchError",
    "__version__",
    "f32",
    "f64",
    "i8",
    "i16",
    "i32",
    "i64",
    "msg",
    "u8",
    "u16",
    "u32",
    "u64",
]
