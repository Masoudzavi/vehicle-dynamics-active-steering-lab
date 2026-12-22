import pytest

from vdlab import params


@pytest.fixture(scope="session")
def cfg():
    return params.load()
