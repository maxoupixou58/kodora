from collections.abc import Iterator

import pytest

from kodora import _core


@pytest.fixture
def router() -> Iterator[_core.Router]:
    """A local router on a free port, like the one `kd run` starts."""
    yield _core.Router()
