"""Parameters: declared by a node, changed by the tools while it runs."""

import threading
import time

import pytest
from test_cli import kd

from kodora import Node, ParamError, TopicError
from kodora._errors import ParamTypeError, UnknownParamError


def test_robot_yaml_values_win_over_defaults(router, monkeypatch) -> None:
    monkeypatch.setenv("KODORA_PARAMS", '{"speed": 1, "label": "fast"}')
    node = Node("avoid", endpoint=router.endpoint)
    # `speed: 1` in robot.yaml, for a number parameter: a number.
    assert node.param("speed", 0.3) == 1.0
    assert isinstance(node.params["speed"], float)
    assert node.param("safe_distance", 0.5) == 0.5
    assert dict(node.params) == {"label": "fast", "safe_distance": 0.5, "speed": 1.0}
    assert "speed" in node.params
    assert len(node.params) == 3
    # The old way of reading robot.yaml values still works.
    assert node.params.get("missing", 7) == 7


def test_values_keep_their_kind(router) -> None:
    node = Node("avoid", endpoint=router.endpoint)
    node.param("speed", 0.3)
    node.params["speed"] = 1
    assert node.params["speed"] == 1.0

    with pytest.raises(ParamTypeError, match=r"is a number \(it is 1.0\)") as failed:
        node.params["speed"] = "fast"
    assert failed.value.code == "KD0907"
    assert isinstance(failed.value, TypeError)

    with pytest.raises(UnknownParamError, match="did you mean `speed`") as failed:
        node.params["sped"]
    assert failed.value.code == "KD0906"
    assert isinstance(failed.value, (ParamError, KeyError))

    with pytest.raises(ParamError):

        @node.on_param("sped")
        def changed(value: float) -> None:
            pass

    with pytest.raises(TopicError, match="not a valid parameter name"):
        node.param("max-speed", 1.0)


def test_kd_param_set_changes_a_running_node(router, tmp_path) -> None:
    node = Node("avoid", endpoint=router.endpoint)
    node.param("speed", 0.3)
    seen: list[float] = []

    @node.on_param("speed")
    def speed_changed(value: float) -> None:
        seen.append(value)
        node.stop()

    thread = threading.Thread(target=node.spin, daemon=True)
    thread.start()
    # The tools find the router through KODORA_ENDPOINT.
    env = {"KODORA_ENDPOINT": router.endpoint}
    result = kd("param", "set", "avoid.speed", "0.5", cwd=tmp_path, env=env)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout == (
        "avoid.speed: 0.3 → 0.5\n(changed while the robot runs: robot.yaml is not modified)\n"
    )
    thread.join(timeout=10)
    assert seen == [0.5]
    assert node.params["speed"] == 0.5

    deadline = time.monotonic() + 10
    while "0.5" not in (out := kd("param", "get", "avoid.speed", cwd=tmp_path, env=env).stdout):
        assert time.monotonic() < deadline, out
    out = kd("param", "list", cwd=tmp_path, env=env).stdout
    assert out.splitlines() == ["PARAMETER    VALUE", "avoid.speed  0.5"], out

    result = kd("param", "set", "avoid.speed", "fast", cwd=tmp_path, env=env)
    assert result.returncode == 1
    assert result.stderr.startswith(
        "error[KD0907]: the parameter `speed` of node `avoid` is a number (it is 0.5): "
        'it cannot be set to text "fast".'
    ), result.stderr

    result = kd("param", "set", "avod.speed", "1", cwd=tmp_path, env=env)
    assert result.returncode == 1
    assert result.stderr == (
        "error[KD0908]: no node named `avod` is running\n  fix: did you mean `avoid`?\n"
    )
