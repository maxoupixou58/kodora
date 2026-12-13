"""The parts library and `kd parts`."""

import json
from pathlib import Path

from test_cli import kd


def test_parts_lists_shows_and_searches_the_library(tmp_path: Path) -> None:
    result = kd("parts", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    for part in ["raspberry-pi-4b", "rplidar-a1", "l298n", "chassis-2wd-acrylic"]:
        assert part in result.stdout

    result = kd("parts", "rplidar-a1", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    assert "Slamtec RPLIDAR A1" in result.stdout
    assert "https://www.slamtec.com/en/Lidar/A1" in result.stdout

    result = kd("parts", "--search", "lidar", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    assert "ld19" in result.stdout
    assert "l298n" not in result.stdout

    result = kd("parts", "rplidar-a2", cwd=tmp_path)
    assert result.returncode == 1
    assert "KD1203" in result.stderr
    assert "did you mean `rplidar-a1`?" in result.stderr


def test_a_project_adds_its_own_parts(tmp_path: Path) -> None:
    library = json.loads(kd("parts", "--json", cwd=tmp_path).stdout)
    lidar = next(part for part in library if part["id"] == "rplidar-a1")
    assert lidar["specs"]["range_max"]["value"] == 12

    (tmp_path / "parts").mkdir()
    own = (
        "id: my-lidar\n"
        "name: My lidar\n"
        "category: [Sensors, Lidars]\n"
        "kind: lidar\n"
        "summary: The lidar of our club.\n"
        "price: { value: 50, unit: EUR, estimated: true }\n"
        "specs:\n"
        "  range_min: { value: 0.1, unit: m, estimated: true }\n"
        "  range_max: { value: 8, unit: m, estimated: true }\n"
        "  rate: { value: 7, unit: Hz, estimated: true }\n"
        "  samples: { value: 3000, unit: 1/s, estimated: true }\n"
        "  supply_voltage: { value: 5, unit: V, estimated: true }\n"
        "  current: { value: 0.3, unit: A, estimated: true }\n"
        "  mass: { value: 0.1, unit: kg, estimated: true }\n"
        "shape:\n"
        "  - cylinder: { radius: 0.03, height: 0.04, at: [0, 0, 0.02], color: dark }\n"
    )
    (tmp_path / "parts" / "my-lidar.yaml").write_text(own)
    result = kd("parts", "my-lidar", "--json", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)["name"] == "My lidar"

    (tmp_path / "parts" / "my-lidar.yaml").write_text(own.replace("unit: Hz", "unit: rpm"))
    result = kd("parts", cwd=tmp_path)
    assert result.returncode == 1
    assert "KD1202" in result.stderr
    assert "`rate` is in Hz, not in rpm" in result.stderr
