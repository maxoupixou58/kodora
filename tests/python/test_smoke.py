import subprocess
import sys

import kodora


def test_version_is_exposed() -> None:
    assert kodora.__version__


def test_cli_version() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "kodora", "--version"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0
    assert kodora.__version__ in result.stdout


def test_cli_unknown_flag_fails() -> None:
    result = subprocess.run(
        [sys.executable, "-m", "kodora", "--does-not-exist"],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 2
