"""The ``Node`` class: publishers, subscribers, timers and the main loop."""

from __future__ import annotations

import inspect
import json
import os
import sys
import time
import typing
from collections.abc import Callable
from typing import Any, Generic, TypeVar

from kodora import _core
from kodora._errors import KodoraError
from kodora._msg import schema_of

M = TypeVar("M")
F = TypeVar("F", bound=Callable[..., Any])

# Longest time spent waiting for messages without returning to Python, so
# Ctrl+C is handled quickly.
_MAX_WAIT = 0.1


class Publisher(Generic[M]):
    """Publishes messages of one type on one topic. Created by ``Node.publisher``."""

    def __init__(self, inner: _core.Publisher, msg_type: type[M]) -> None:
        self._inner = inner
        self.msg_type = msg_type

    @property
    def topic(self) -> str:
        return self._inner.topic

    def publish(self, message: M) -> None:
        """Sends ``message`` to every subscriber of the topic."""
        self._inner.publish(message)

    def __repr__(self) -> str:
        return f"<Publisher {self.topic} ({self.msg_type.__name__})>"


class _Timer:
    def __init__(self, period: float, callback: Callable[[], Any]) -> None:
        self.period = period
        self.callback = callback
        self.next_time = time.monotonic() + period


class Node:
    """A program of your robot.

    ::

        node = Node("talker")
        pub = node.publisher("chatter", Chatter)

        @node.every(seconds=1.0)
        def tick():
            pub.publish(Chatter(text="hello", count=1))

        node.spin()

    When the node is started by ``kd run``, ``name`` can be omitted: the name
    from ``robot.yaml`` is used.
    """

    def __init__(self, name: str | None = None, *, endpoint: str | None = None) -> None:
        name = name or os.environ.get("KODORA_NODE_NAME")
        if not name:
            raise TypeError('give your node a name, for example: Node("talker")')
        self._core = _core.Node(name, endpoint or _core.default_endpoint(), _program())
        self.params: dict[str, Any] = json.loads(os.environ.get("KODORA_PARAMS") or "{}")
        self._callbacks: dict[int, Callable[[Any], Any]] = {}
        self._timers: list[_Timer] = []
        self._running = False

    @property
    def name(self) -> str:
        return self._core.name

    def __repr__(self) -> str:
        return f"<Node {self.name}>"

    # -- publishing -----------------------------------------------------------

    def publisher(self, topic: str, msg_type: type[M]) -> Publisher[M]:
        """Creates a publisher of ``msg_type`` messages on ``topic``."""
        return Publisher(self._core.publisher(topic, schema_of(msg_type)), msg_type)

    # -- subscribing ----------------------------------------------------------

    def subscriber(self, topic: str, msg_type: type[M], callback: Callable[[M], Any]) -> None:
        """Calls ``callback(message)`` for each ``msg_type`` message on ``topic``."""
        subscription = self._core.subscribe(topic, schema_of(msg_type))
        self._callbacks[subscription] = callback

    def subscribe(self, topic: str, msg_type: type | None = None) -> Callable[[F], F]:
        """Decorator form of :meth:`subscriber`.

        The message type is taken from the annotation of the callback
        parameter when ``msg_type`` is not given::

            @node.subscribe("chatter")
            def on_chatter(message: Chatter):
                print(message.text)
        """

        def decorator(callback: F) -> F:
            self.subscriber(topic, msg_type or _message_type_of(callback, topic), callback)
            return callback

        return decorator

    # -- timers ---------------------------------------------------------------

    def every(self, seconds: float) -> Callable[[F], F]:
        """Decorator: calls the function every ``seconds`` seconds while spinning."""
        if not seconds > 0:
            raise ValueError(f"`every` needs a positive period, got {seconds!r}")

        def decorator(callback: F) -> F:
            self._timers.append(_Timer(float(seconds), callback))
            return callback

        return decorator

    # -- main loop ------------------------------------------------------------

    def spin_once(self, timeout: float = _MAX_WAIT) -> None:
        """Runs due timers, then handles at most one message (waiting up to ``timeout``)."""
        now = time.monotonic()
        for timer in self._timers:
            if now >= timer.next_time:
                # Keep a steady rhythm; skip missed ticks instead of bursting.
                timer.next_time += timer.period
                if timer.next_time < now:
                    timer.next_time = now + timer.period
                timer.callback()
        if self._timers:
            next_time = min(timer.next_time for timer in self._timers)
            timeout = min(timeout, max(0.0, next_time - time.monotonic()))
        received = self._core.recv(timeout)
        if received is None:
            return
        subscription, message, error = received
        if error is not None:
            _report(self.name, error)
            return
        callback = self._callbacks.get(subscription)
        if callback is not None:
            callback(message)

    def spin(self) -> None:
        """Runs the node until Ctrl+C (or until :meth:`stop` is called)."""
        self._running = True
        try:
            while self._running:
                self.spin_once(_MAX_WAIT)
        except KeyboardInterrupt:
            pass
        finally:
            self._running = False

    def stop(self) -> None:
        """Makes :meth:`spin` return (for example from a callback)."""
        self._running = False


def _program() -> str:
    """What runs this node, shown by the tools: the script from ``robot.yaml``."""
    program = os.environ.get("KODORA_NODE_PROGRAM")
    if program:
        return program
    script = sys.argv[0] if sys.argv else ""
    return os.path.basename(script) or "python"


def _message_type_of(callback: Callable[..., Any], topic: str) -> type:
    params = list(inspect.signature(callback).parameters.values())
    hints = typing.get_type_hints(callback) if params else {}
    if not params or params[0].name not in hints:
        raise TypeError(
            f"cannot tell which message type `{getattr(callback, '__name__', callback)}` "
            f"expects on `{topic}`. Annotate its parameter, for example:\n\n"
            f'    @node.subscribe("{topic}")\n'
            f"    def {getattr(callback, '__name__', 'callback')}(message: MyMessage): ...\n"
        )
    return hints[params[0].name]


def _report(node: str, error: BaseException) -> None:
    """Prints a problem that must not stop the node (e.g. a type mismatch)."""
    if isinstance(error, KodoraError):
        print(f"error[{error.code}] in node `{node}`: {error.message}", file=sys.stderr)
    else:
        print(f"error in node `{node}`: {error}", file=sys.stderr)
