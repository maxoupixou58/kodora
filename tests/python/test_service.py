"""Services: a node answers the requests of other nodes."""

import threading
from collections.abc import Iterator
from contextlib import contextmanager

import pytest

from kodora import Node, ServiceError, ServiceTimeoutError, TopicError, msg
from kodora.msgs import Empty


@msg
class Number:
    value: float


@msg
class Text:
    text: str


@contextmanager
def spinning(node: Node) -> Iterator[Node]:
    """Runs ``node.spin()`` on a thread, as ``kd run`` would run the node."""
    thread = threading.Thread(target=node.spin, daemon=True)
    thread.start()
    try:
        yield node
    finally:
        node.stop()
        thread.join(timeout=5)


@pytest.fixture
def doubler(router) -> Iterator[Node]:
    node = Node("doubler", endpoint=router.endpoint)
    resets: list[str] = []

    @node.service("double")
    def double(request: Number) -> Number:
        if request.value < 0:
            raise ValueError("negative numbers are not allowed")
        return Number(value=request.value * 2)

    @node.service("reset")
    def reset() -> None:
        resets.append("reset")

    @node.service("wrong")
    def wrong(request: Number) -> Number:
        return Text(text="oops")  # type: ignore[return-value]

    node.resets = resets  # type: ignore[attr-defined]
    with spinning(node):
        yield node


def test_a_node_calls_a_service(router, doubler) -> None:
    caller = Node("caller", endpoint=router.endpoint)
    answer = caller.call("double", Number(value=21), returns=Number)
    assert answer == Number(value=42)

    # No request and no answer: `Empty` on both sides.
    assert caller.call("/reset") == Empty()
    assert doubler.resets == ["reset"]  # type: ignore[attr-defined]


def test_a_failing_service_reports_its_error_and_keeps_running(router, doubler, capfd) -> None:
    caller = Node("caller", endpoint=router.endpoint)
    # More than the 2 s of a call: printing the traceback can take long on
    # a busy Windows machine, and this test is about the error, not the time.
    with pytest.raises(ServiceError) as failed:
        caller.call("double", Number(value=-1), returns=Number, timeout=10)
    assert failed.value.code == "KD0904"
    assert "ValueError: negative numbers are not allowed" in failed.value.message
    # The traceback is printed by the node offering the service...
    err = capfd.readouterr().err
    assert "error in service `/double` of node `doubler`" in err
    assert "Traceback" in err
    # ...which still answers.
    assert caller.call("double", Number(value=1), returns=Number, timeout=10) == Number(value=2)

    # Answering the wrong type is a failure of the service too.
    with pytest.raises(ServiceError, match="wrong message") as failed:
        caller.call("wrong", Number(value=1), returns=Number, timeout=10)
    assert failed.value.code == "KD0904"


def test_types_must_match(router, doubler) -> None:
    caller = Node("caller", endpoint=router.endpoint)
    with pytest.raises(ServiceError, match="its request is Number") as failed:
        caller.call("double", Text(text="21"), returns=Number)
    assert failed.value.code == "KD0903"

    with pytest.raises(ServiceError, match="its response is Number") as failed:
        caller.call("double", Number(value=21), returns=Text)
    assert failed.value.code == "KD0903"


def test_unknown_service_suggests_a_close_name(router, doubler) -> None:
    caller = Node("caller", endpoint=router.endpoint)
    with pytest.raises(ServiceError, match="did you mean `/double`") as failed:
        caller.call("doubel", Number(value=1), returns=Number, timeout=0.3)
    assert failed.value.code == "KD0901"


def test_slow_service_times_out(router) -> None:
    busy = Node("busy", endpoint=router.endpoint)

    @busy.service("slow")
    def slow() -> None:
        pass

    # `busy` never spins, so it never answers.
    caller = Node("caller", endpoint=router.endpoint)
    with pytest.raises(ServiceTimeoutError) as failed:
        caller.call("slow", timeout=0.3)
    assert failed.value.code == "KD0902"
    assert isinstance(failed.value, TimeoutError)


def test_calling_its_own_service_is_an_error(router) -> None:
    node = Node("lonely", endpoint=router.endpoint)

    @node.service("ping")
    def ping() -> None:
        pass

    with pytest.raises(ServiceError) as failed:
        node.call("ping")
    assert failed.value.code == "KD0905"


def test_service_types_need_annotations(router) -> None:
    node = Node("node", endpoint=router.endpoint)
    with pytest.raises(TypeError, match="Annotate its parameter"):

        @node.service("double")
        def double(request):  # noqa: ANN001, ANN202
            return request

    with pytest.raises(TopicError, match="not a valid service name"):

        @node.service("sim reset")
        def reset() -> None:
            pass
