"""Entry points of the `kodora` and `kd` commands, and of the app."""

import importlib.metadata
import json
import os
import sys
import urllib.parse
import urllib.request

from kodora import _core

# Read by `kd new` and the app (see `kodora_project::new::SOURCE_ENV`).
_SOURCE_ENV = "KODORA_SOURCE"
# The interpreter where Kodora is installed: the app runs `kd run` with it
# (see crates/kodora-cli/src/app.rs).
_PYTHON_ENV = "KODORA_PYTHON"


def main() -> None:
    _prepare()
    sys.exit(_core.cli_main(sys.argv))


def app() -> None:
    """The app (`kodora-app`): its home screen, without a terminal."""
    _prepare()
    # Without a terminal, errors are shown in a dialog box too.
    sys.exit(_core.cli_main([sys.argv[0], "app", "--error-dialog", *sys.argv[1:]]))


def _prepare() -> None:
    os.environ[_PYTHON_ENV] = sys.executable
    _use_this_kodora_for_new_projects()


def _use_this_kodora_for_new_projects() -> None:
    """When this Kodora was not installed from PyPI (from a wheel file, or
    from its source folder), new projects use the same one: until Kodora is
    on PyPI, that is the only way they can get it."""
    if not os.environ.get(_SOURCE_ENV) and (source := _installed_from()):
        os.environ[_SOURCE_ENV] = source


def _installed_from() -> str | None:
    """The local wheel or folder this package was installed from, if any
    (``direct_url.json``, see PEP 610)."""
    try:
        text = importlib.metadata.distribution("kodora").read_text("direct_url.json")
        url = json.loads(text or "{}").get("url", "")
    except (importlib.metadata.PackageNotFoundError, ValueError, AttributeError):
        return None
    if not isinstance(url, str) or not url.startswith("file:"):
        return None
    path = urllib.request.url2pathname(urllib.parse.urlparse(url).path)
    return path if os.path.exists(path) else None
