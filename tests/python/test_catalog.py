"""The ready-made nodes of Kodora (`use:` in robot.yaml) and `kd catalog`."""

import json
import time
from pathlib import Path

import pytest
from test_cli import kd
from test_live import running

NODES = ["avoid", "wall_follower", "go_to", "patrol", "wander", "safety_stop"]


def cards(project: Path) -> dict[str, dict]:
    result = kd("catalog", "--json", cwd=project)
    assert result.returncode == 0, result.stderr
    return {card["name"]: card for card in json.loads(result.stdout)}


def described(card: dict) -> dict:
    """What a node with this card should say about itself when it runs."""

    def topics(ports: dict) -> list[tuple[str, str]]:
        return sorted((f"/{topic}", port["type"]) for topic, port in ports.items())

    return {
        "publishers": topics(card["outputs"]),
        "subscribers": topics(card["inputs"]),
        "params": {name: param["default"] for name, param in card["params"].items()},
    }


def describes(node: dict) -> dict:
    """What a running node says about itself (`kd node list --json`)."""

    def topics(infos: list[dict]) -> list[tuple[str, str]]:
        return sorted((info["topic"], info["type"]) for info in infos)

    return {
        "publishers": topics(node["publishers"]),
        "subscribers": topics(node["subscribers"]),
        "params": node["params"],
    }


def test_catalog_lists_and_shows_the_nodes(tmp_path: Path) -> None:
    result = kd("catalog", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    for name in NODES:
        assert name in result.stdout
    result = kd("catalog", "go_to", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    assert "use: go_to" in result.stdout
    result = kd("catalog", "goto", cwd=tmp_path)
    assert result.returncode == 1
    assert "KD0510" in result.stderr
    assert "did you mean `use: go_to`?" in result.stderr


@pytest.fixture(scope="module")
def every_node(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """A simulated robot that uses every ready-made node."""
    root = tmp_path_factory.mktemp("catalog")
    assert kd("new", "rover", "--template", "mobile-robot", cwd=root).returncode == 0
    project = root / "rover"
    nodes = "".join(f"  {name}:\n    use: {name}\n" for name in NODES)
    # A second avoid, under another name.
    nodes += "  avoid_2:\n    use: avoid\n    params: { speed: 0.1 }\n"
    (project / "robot.yaml").write_text(
        f"name: rover\nsimulator:\n  world: worlds/room.yaml\nnodes:\n{nodes}",
        encoding="utf-8",
    )
    return project


def test_every_ready_made_node_runs_as_its_card_says(every_node: Path) -> None:
    expected = {name: described(card) for name, card in cards(every_node).items()}
    assert sorted(expected) == sorted(NODES)
    with running(every_node) as log:
        deadline = time.monotonic() + 60
        while True:
            result = kd("node", "list", "--json", cwd=every_node)
            assert result.returncode == 0, result.stderr
            nodes = {node["name"]: node for node in json.loads(result.stdout)}
            found = {name: describes(nodes[name]) for name in NODES if name in nodes}
            if found == expected and "avoid_2" in nodes:
                break
            assert time.monotonic() < deadline, (
                f"{json.dumps(found, indent=1)}\n{log.read_text(encoding='utf-8')}"
            )
            time.sleep(0.3)
        for name in NODES:
            assert nodes[name]["program"] == f"use: {name}"
        # It runs under the name robot.yaml gives it.
        assert nodes["avoid_2"]["program"] == "use: avoid"
        assert nodes["avoid_2"]["params"]["speed"] == 0.1
        # They keep running with the simulator: no error, no node that ends.
        time.sleep(3)
        output = log.read_text(encoding="utf-8")
        assert "Traceback" not in output, output
        assert "exited" not in output, output
        assert "started (use: safety_stop)" in output, output
