"""The ``Node`` class: publishers, subscribers, timers and the main loop."""

from __future__ import annotations

import inspect
import json
import os
import sys
import time
import traceback
import typing
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass
from typing import Any, Generic, TypeVar, overload

from kodora import _core
from kodora._errors import KodoraError
from kodora._msg import schema_of
from kodora.msgs import Empty

M = TypeVar("M")
T = TypeVar("T")
F = TypeVar("F", bound=Callable[..., Any])

# Longest time spent waiting for messages without returning to Python, so
# Ctrl+C is handled quickly.
_MAX_WAIT = 0.1

# How long `Node.call` waits for an answer by default, in seconds.
_CALL_TIMEOUT = 2.0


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


class Params(Mapping[str, Any]):
    """The parameters of a node and their current values: ``node.params``.

    Values change when a tool changes them (``kd param set``, the window):
    read ``node.params["speed"]`` where you use the value, so the node
    follows. Setting ``node.params["speed"] = 0.5`` checks the kind of the
    value.
    """

    def __init__(self, core: _core.Node) -> None:
        self._core = core

    def __getitem__(self, name: str) -> Any:
        return json.loads(self._core.param(name))

    def __setitem__(self, name: str, value: Any) -> None:
        self._core.set_param(name, json.dumps(value))

    def __iter__(self) -> Iterator[str]:
        return iter(self._core.param_names())

    def __len__(self) -> int:
        return len(self._core.param_names())

    def __repr__(self) -> str:
        return f"Params({dict(self)!r})"


@dataclass
class _Service:
    callback: Callable[..., Any]
    takes_request: bool


class Node:
    """A program of your robot.

    ::

        node = Node("talker")
        pub = node.publisher("chatter", Chatter)

        @node.every(seconds=1.0)
        def tick():
            pub.publish(Chatter(text="hello", count=1))

        node.spin()

    When the node is started by ``kd run``, it takes the name it has in
    ``robot.yaml`` (``name`` can then be omitted): the same code can run as
    two nodes, for example two ``use: avoid``.
    """

    def __init__(self, name: str | None = None, *, endpoint: str | None = None) -> None:
        name = os.environ.get("KODORA_NODE_NAME") or name
        if not name:
            raise TypeError('give your node a name, for example: Node("talker")')
        self._core = _core.Node(name, endpoint or _core.default_endpoint(), _program())
        self.params = Params(self._core)
        # Parameters and renamed topics from robot.yaml, given by `kd run`.
        for param, value in json.loads(os.environ.get("KODORA_PARAMS") or "{}").items():
            self._core.declare_param(param, json.dumps(value))
        for topic, to in json.loads(os.environ.get("KODORA_TOPICS") or "{}").items():
            self._core.rename_topic(topic, to)
        self._param_callbacks: dict[str, list[Callable[[Any], Any]]] = {}
        self._callbacks: dict[int, Callable[[Any], Any]] = {}
        self._services: dict[int, _Service] = {}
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

    # -- parameters -----------------------------------------------------------

    def param(self, name: str, default: T) -> T:
        """Declares the parameter ``name`` and returns its value.

        Tools can change it while the node runs (``kd param set avoid.speed
        0.5``), so read the current value with ``node.params[name]`` where
        you use it::

            node.param("speed", 0.3)  # m/s

            @node.subscribe("scan")
            def on_scan(scan: LaserScan) -> None:
                cmd.publish(Twist.drive(node.params["speed"], 0.0))

        The value from ``robot.yaml`` (``params:``) wins over ``default``;
        it must be of the same kind (an integer is accepted for a number).
        """
        return json.loads(self._core.declare_param(name, json.dumps(default)))  # type: ignore[no-any-return]

    def on_param(self, name: str) -> Callable[[F], F]:
        """Decorator: calls the function with the new value when a tool
        changes the parameter ``name``::

            @node.on_param("speed")
            def speed_changed(value: float) -> None:
                print("new speed:", value)
        """
        self.params[name]  # an unknown parameter is reported now, not never

        def decorator(callback: F) -> F:
            self._param_callbacks.setdefault(name, []).append(callback)
            return callback

        return decorator

    # -- services -------------------------------------------------------------

    def service(self, name: str) -> Callable[[F], F]:
        """Decorator: answers the service ``name`` with the function.

        The request and answer types come from the annotations::

            @node.service("double")
            def double(request: Number) -> Number:
                return Number(value=request.value * 2)

        A function without parameter takes no request (``Empty``); one
        without return annotation answers ``Empty``. If the function raises
        an exception, the caller gets it as an error and the node keeps
        running.
        """

        def decorator(callback: F) -> F:
            request, response, takes_request = _service_types(callback, name)
            service = self._core.serve(name, schema_of(request), schema_of(response))
            self._services[service] = _Service(callback, takes_request)
            return callback

        return decorator

    @overload
    def call(self, service: str, request: Any = None, *, timeout: float = ...) -> Empty: ...

    @overload
    def call(
        self, service: str, request: Any = None, *, returns: type[M], timeout: float = ...
    ) -> M: ...

    def call(
        self,
        service: str,
        request: Any = None,
        *,
        returns: type[Any] = Empty,
        timeout: float = _CALL_TIMEOUT,
    ) -> Any:
        """Calls ``service`` (offered by another node) and returns its answer.

        ::

            result = node.call("double", Number(value=21), returns=Number)
            node.call("sim/reset")  # no request, no answer

        Waits up to ``timeout`` seconds, also for a node that is starting.
        Raises :class:`ServiceError` when nobody offers the service, the types
        differ or the service fails, and :class:`ServiceTimeoutError` when it
        does not answer in time.
        """
        if request is None:
            request = Empty()
        return self._core.call(
            service, schema_of(type(request)), request, schema_of(returns), timeout
        )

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
        for name, value in self._core.param_changes():
            new_value = json.loads(value)
            print(f"parameter `{name}` changed to {value}")
            for param_callback in self._param_callbacks.get(name, ()):
                param_callback(new_value)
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
        subscription, message, error, responder = received
        if responder is not None:
            self._answer(subscription, message, error, responder)
            return
        if error is not None:
            _report(self.name, error)
            return
        callback = self._callbacks.get(subscription)
        if callback is not None:
            callback(message)

    def _answer(
        self, service_id: int, request: Any, error: BaseException | None, responder: Any
    ) -> None:
        service = self._services.get(service_id)
        if error is not None or service is None:
            if error is not None:
                _report(self.name, error)
            responder.fail(str(error) if error is not None else "the service was withdrawn")
            return
        try:
            answer = service.callback(request) if service.takes_request else service.callback()
            responder.reply(Empty() if answer is None else answer)
        except Exception as exc:  # noqa: BLE001 - reported to the caller, the node goes on
            print(
                f"error in service `{responder.service}` of node `{self.name}`:",
                file=sys.stderr,
            )
            traceback.print_exc()
            responder.fail(f"{type(exc).__name__}: {exc}")

    def spin(self) -> None:
        """Runs the node until the robot stops (Ctrl+C, or ``kd run`` stops or
        restarts it), or until :meth:`stop` is called.

        The code after ``spin()`` then runs: a node can say goodbye or stop
        its motors there.
        """
        self._running = True
        try:
            while self._running and not self._core.shutdown_requested():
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


def _service_types(callback: Callable[..., Any], name: str) -> tuple[type, type, bool]:
    """Request type, answer type, and whether ``callback`` takes the request."""
    params = list(inspect.signature(callback).parameters.values())
    hints = typing.get_type_hints(callback)
    if not params:
        request: type = Empty
    elif params[0].name in hints:
        request = hints[params[0].name]
    else:
        function = getattr(callback, "__name__", "callback")
        raise TypeError(
            f"cannot tell which request type `{function}` takes for the service `{name}`. "
            "Annotate its parameter, for example:\n\n"
            f'    @node.service("{name}")\n'
            f"    def {function}(request: MyRequest) -> MyAnswer: ...\n"
        )
    response = hints.get("return")
    if response is None or response is type(None):
        response = Empty
    return request, response, bool(params)


def _report(node: str, error: BaseException) -> None:
    """Prints a problem that must not stop the node (e.g. a type mismatch)."""
    if isinstance(error, KodoraError):
        print(f"error[{error.code}] in node `{node}`: {error.message}", file=sys.stderr)
    else:
        print(f"error in node `{node}`: {error}", file=sys.stderr)
