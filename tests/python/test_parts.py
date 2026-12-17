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


def test_check_finds_what_the_real_robot_would_get_wrong(tmp_path: Path) -> None:
    result = kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path)
    assert result.returncode == 0, result.stderr
    rover = tmp_path / "rover"
    # The template is wired as a real car would be.
    result = kd("parts", "--check", cwd=rover)
    assert result.returncode == 0, result.stderr
    assert "No problem found" in result.stdout, result.stdout
    assert "robot: 0.74 kg, about 225 EUR" in result.stdout, result.stdout

    # The Pi straight on the battery, the lidar on the wrong port, two IMUs
    # at the same address.
    yaml = (rover / "robot.yaml").read_text()
    yaml = yaml.replace("power: regulator }", "power: battery }")
    yaml = yaml.replace("port: pi.usb", "port: pi.i2c")
    yaml = yaml.replace(
        "nodes:",
        "  imu: { part: mpu-6050, at: [0.02, 0.04, 0], port: pi.i2c }\n"
        "  imu2: { part: mpu-6050, at: [0.02, -0.04, 0], port: pi.i2c }\n"
        "nodes:",
    )
    (rover / "robot.yaml").write_text(yaml)
    result = kd("parts", "--check", cwd=rover)
    assert result.returncode == 0, result.stderr
    out = result.stdout
    assert "warning[KD1250]: `pi` (Raspberry Pi 4 Model B) gets 7.2 V" in out, out
    assert "fix: power it through a regulator set to 5.1 V" in out, out
    assert "warning[KD1256]: `lidar` is on `port: pi.i2c`" in out, out
    assert "warning[KD1257]: `imu2` and `imu` are both at 0x68" in out, out
    assert "3 problems: the simulated robot runs, the real one may not." in out, out

    # Without parts, there is nothing to check.
    (tmp_path / "robot.yaml").write_text("name: r\nnodes:\n  a:\n    use: avoid\n")
    result = kd("parts", "--check", cwd=tmp_path)
    assert result.returncode == 1
    assert "KD1211" in result.stderr


def test_shopping_list_counts_each_part(tmp_path: Path) -> None:
    assert kd("new", "rover", "--template", "mobile-robot", cwd=tmp_path).returncode == 0
    rover = tmp_path / "rover"
    result = kd("parts", "--shopping-list", cwd=rover)
    assert result.returncode == 0, result.stderr
    lines = result.stdout.splitlines()
    assert lines[0].split() == ["QTY", "PART", "NAME", "EACH", "TOTAL"]
    motors = next(line for line in lines if "jga25-370-encoder" in line)
    assert motors.split()[0] == "2", motors
    assert "Total: about 225 EUR" in result.stdout, result.stdout

    result = kd("parts", "--shopping-list", "--csv", cwd=rover)
    assert result.returncode == 0, result.stderr
    rows = result.stdout.splitlines()
    assert rows[0] == "part,name,quantity,price_each_eur,total_eur,parts"
    assert "wheel-65mm,65 mm rubber wheel,2,2.00,4.00,wheel_left wheel_right" in rows
