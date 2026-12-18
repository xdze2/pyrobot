import pytest


@pytest.fixture(autouse=True)
def _isolated_home(tmp_path, monkeypatch):
    """Saved maps and logs go to ~: keep tests away from the real one."""
    monkeypatch.setenv("HOME", str(tmp_path))
