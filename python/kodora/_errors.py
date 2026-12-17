"""Kodora exceptions.

Every Kodora error has a stable code (``KD0303``...) and a message that says
what happened and how to fix it.
"""

from __future__ import annotations


class KodoraError(Exception):
    """Base class of all Kodora errors."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message

    def __str__(self) -> str:
        return f"[{self.code}] {self.message}"


class MessageError(KodoraError, TypeError):
    """A message does not match its definition (wrong field type...)."""


class TopicError(KodoraError, ValueError):
    """Invalid topic, node, service or parameter name."""


class RouterUnreachableError(KodoraError):
    """The node cannot reach the Kodora router."""


class TypeMismatchError(KodoraError):
    """A publisher and a subscriber use different message types on a topic."""


class ServiceError(KodoraError):
    """A service call failed: unknown service, wrong types, or the service failed."""


class ServiceTimeoutError(ServiceError, TimeoutError):
    """A service did not answer in time."""


class ParamError(KodoraError):
    """A parameter is unknown, or a value of the wrong kind was given."""


class UnknownParamError(ParamError, KeyError):
    """No parameter has this name."""


class ParamTypeError(ParamError, TypeError):
    """A value is not of the same kind as the parameter."""


class RobotError(KodoraError):
    """The robot of robot.yaml has no parts, or no part of this name."""


class PartError(RobotError, AttributeError):
    """A part of the robot cannot do this: ``robot.pi.drive(...)``."""


_CLASSES: dict[str, type[KodoraError]] = {
    "KD01": MessageError,  # invalid message definition
    "KD02": MessageError,  # encoding / decoding
    "KD0301": TopicError,
    "KD0302": TopicError,
    "KD0303": RouterUnreachableError,
    "KD0305": TopicError,  # invalid service name
    "KD0306": TopicError,  # invalid parameter name
    "KD0401": TypeMismatchError,
    "KD09": ServiceError,
    "KD0902": ServiceTimeoutError,
    "KD0906": UnknownParamError,
    "KD0907": ParamTypeError,
    "KD1211": RobotError,
}


def make_error(code: str, message: str) -> KodoraError:
    """Builds the exception matching ``code`` (called from Rust)."""
    cls = _CLASSES.get(code) or _CLASSES.get(code[:4]) or KodoraError
    return cls(code, message)
