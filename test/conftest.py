"""The robot's saved sign-in has a second place in the user's home (engine.py's home_credential_path). No test reads or
writes the real one of the machine it runs on."""
import pytest


@pytest.fixture(autouse=True)
def _home_of_the_sign_in(tmp_path_factory, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path_factory.mktemp("config_home")))
