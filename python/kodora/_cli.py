"""Entry point of the `kodora` and `kd` commands."""

import sys

from kodora import _core


def main() -> None:
    sys.exit(_core.cli_main(sys.argv))
