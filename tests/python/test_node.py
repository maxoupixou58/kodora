import time

import pytest

import kodora
from kodora import Node, RouterUnreachableError, TopicError, msg


@msg
class Chatter:
    text: str
    count: int


def spin_until(node: Node, condition, timeout: float = 10.0) -> None:
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        node.spin_once(0.05)


def test_two_nodes_exchange_messages(router) -> None:
    talker = Node("talker", endpoint=router.endpoint)
    listener = Node("listener", endpoint=router.endpoint)
    received: list[Chatter] = []

    @listener.subscribe("chatter")
    def on_chatter(message: Chatter) -> None:
        received.append(message)

    pub = talker.publisher("chatter", Chatter)
    assert pub.topic == "/chatter"

    def got_one() -> bool:
        pub.publish(Chatter(text="hello", count=len(received)))
        return bool(received)

    spin_until(listener, got_one)
    assert received[0].text == "hello"
    assert isinstance(received[0], Chatter)


def test_timer_runs_while_spinning(router) -> None:
    node = Node("ticker", endpoint=router.endpoint)
    ticks: list[float] = []

    @node.every(seconds=0.05)
    def tick() -> None:
        ticks.append(time.monotonic())
        if len(ticks) == 3:
            node.stop()

    start = time.monotonic()
    node.spin()
    assert len(ticks) == 3
    assert time.monotonic() - start >= 0.14


def test_type_mismatch_is_reported_not_delivered(router, capsys) -> None:
    @msg
    class Chatter:  # same name, different fields
        text: str

    talker = Node("talker", endpoint=router.endpoint)
    listener = Node("listener", endpoint=router.endpoint)
    received = []
    listener.subscriber("chatter", Chatter, received.append)
    pub = talker.publisher("chatter", globals()["Chatter"])

    def reported() -> bool:
        pub.publish(globals()["Chatter"](text="hi", count=1))
        return "KD0401" in capsys.readouterr().err

    spin_until(listener, reported)
    assert received == []


def test_params_come_from_the_environment(router, monkeypatch) -> None:
    monkeypatch.setenv("KODORA_PARAMS", '{"rate_hz": 2}')
    monkeypatch.setenv("KODORA_NODE_NAME", "from_env")
    node = Node(endpoint=router.endpoint)
    assert node.name == "from_env"
    assert node.params == {"rate_hz": 2}
    # The name of robot.yaml wins over the one in the code: the same code
    # can run as two nodes.
    assert Node("avoid", endpoint=router.endpoint).name == "from_env"


def test_node_without_router_explains_kd_run() -> None:
    with pytest.raises(RouterUnreachableError, match="kd run") as info:
        Node("lonely", endpoint="127.0.0.1:1")
    assert info.value.code == "KD0303"


def test_invalid_topic_is_explained(router) -> None:
    node = Node("talker", endpoint=router.endpoint)
    with pytest.raises(TopicError, match="not a valid topic name"):
        node.publisher("cmd vel", Chatter)


def test_publisher_needs_a_msg_class(router) -> None:
    node = Node("talker", endpoint=router.endpoint)
    with pytest.raises(TypeError, match="@kodora.msg"):
        node.publisher("chatter", dict)


def test_subscribe_needs_an_annotation(router) -> None:
    node = Node("listener", endpoint=router.endpoint)
    with pytest.raises(TypeError, match="Annotate its parameter"):

        @node.subscribe("chatter")
        def on_chatter(message) -> None: ...


def test_public_api() -> None:
    for name in ["Node", "msg", "KodoraError", "TypeMismatchError", "i32", "f32"]:
        assert hasattr(kodora, name)
