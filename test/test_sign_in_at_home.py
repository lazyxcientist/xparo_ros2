"""The robot's own sign-in outlives the workspace.

Tester round 3 (27 December 2026, finding R3-9): the credential lay only in install/xparo/lib/python3.*/site-packages/
config. `rm -rf build install log` and a new `colcon build`, the most common habit of ROS 2 people, signed the robot out:
without the key in the command the log said "answered 500 during the handshake: it is probably being deployed or is
overloaded" for ever, and with the key the server refused it (robot_credential_required) until the Owner reset it.
"""
import json
import os
import stat
from unittest.mock import MagicMock, patch

import pytest

from xparo import engine as engine_module
from xparo.engine import Engine, home_credential_path


class _Workspace:
    """One checkout with its own install folder; `clean()` is rm -rf install."""

    def __init__(self, path):
        self.file = path / "config" / "credential.json"

    def start(self, key="", project="proj-a", **kwargs):
        real_load = Engine._load_persisted_credential

        def load(robot):  # this robot's workspace is not the folder the tests run from
            robot.xparo_credential_path = str(self.file)
            return real_load(robot)
        with patch.object(Engine, "_load_persisted_credential", load):
            robot = Engine(key, project, **{"connection_type": "websocket", **kwargs})
        robot.call_message = lambda message, **_: None
        return robot

    def clean(self):
        self.file.unlink()


@pytest.fixture
def workspace(tmp_path):
    return _Workspace(tmp_path / "ws")


def _presents(robot):
    return robot.transport.socket_full_url.split("/ws/chatbot_api/")[1].split("/")[0]


def test_a_clean_rebuild_keeps_the_robot_signed_in(workspace):
    first = workspace.start(key="the-project-key")
    assert _presents(first) == "the-project-key"
    first.on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-1"})

    workspace.clean()
    again = workspace.start()  # the World command: no key in it
    assert _presents(again) == "cred-1"
    assert again.transport.on_persisted_credential_rejected == again._fall_back_to_raw_secret


def test_two_projects_on_one_computer_keep_their_own_sign_in(workspace):
    workspace.start(key="key-a", project="proj-a").on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-a"})
    workspace.start(key="key-b", project="proj-b").on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-b"})
    assert _presents(workspace.start(project="proj-a")) == "cred-a"
    assert _presents(workspace.start(project="proj-b")) == "cred-b"


def test_a_copied_disk_image_does_not_use_it(workspace, monkeypatch):
    monkeypatch.setenv("XPARO_DEVICE_ID", "SB-0008")
    workspace.start(key="k").on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-of-8"})
    workspace.clean()
    monkeypatch.setenv("XPARO_DEVICE_ID", "SB-0009")
    assert _presents(workspace.start(key="k")) == "k"


def test_a_robot_that_signed_in_before_gets_its_second_place_at_the_next_start(workspace):
    workspace.file.parent.mkdir(parents=True)
    workspace.file.write_text(json.dumps({"value": "cred-old", "project_id": "proj-a"}))
    assert _presents(workspace.start()) == "cred-old"
    workspace.clean()
    assert _presents(workspace.start()) == "cred-old"


def test_only_the_owner_can_read_it(workspace):
    robot = workspace.start(key="k")
    robot.on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-1"})
    path = robot._home_credential_path()
    assert path.startswith(os.environ["XDG_CONFIG_HOME"])
    assert stat.S_IMODE(os.stat(path).st_mode) == 0o600
    assert stat.S_IMODE(os.stat(os.path.dirname(path)).st_mode) == 0o700


def test_a_project_or_device_id_never_leads_out_of_the_folder(monkeypatch):
    path = home_credential_path("../../etc/passwd", "a/../../b c")
    folder = os.path.join(os.environ["XDG_CONFIG_HOME"], "xparo", "sign_in")
    assert os.path.dirname(os.path.abspath(path)) == folder
    monkeypatch.delenv("XDG_CONFIG_HOME")
    assert home_credential_path("p", "d") == os.path.join(os.path.expanduser("~"), ".config", "xparo", "sign_in", "p_d.json")


def test_the_one_written_last_counts(workspace):
    robot = workspace.start(key="k")
    robot.on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-1"})
    os.utime(workspace.file, (1, 1))  # this workspace is old; another one signed in again after a reset
    robot._keep_credential_at_home("cred-2")
    assert _presents(workspace.start()) == "cred-2"
    # and the other way round
    robot._write_credential(str(workspace.file), "cred-3")
    os.utime(robot._home_credential_path(), (1, 1))
    assert _presents(workspace.start()) == "cred-3"


@pytest.mark.parametrize("content", ["", "{", "[]", '"x"', '{"project_id": "proj-a"}', '{"value": "x"}', "\udcff"])
def test_a_broken_file_is_no_sign_in_and_no_crash(workspace, content):
    robot = workspace.start(key="k")
    path = robot._home_credential_path()
    os.makedirs(os.path.dirname(path))
    with open(path, "wb") as file:
        file.write(content.encode("utf-8", "surrogateescape"))
    assert _presents(workspace.start(key="k")) == "k"


def test_a_home_that_cannot_be_written_is_said_and_the_robot_works(workspace, monkeypatch, capsys):
    blocked = os.path.join(os.environ["XDG_CONFIG_HOME"], "a_file")
    open(blocked, "w").close()
    monkeypatch.setenv("XDG_CONFIG_HOME", blocked)
    robot = workspace.start(key="k")
    robot.on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-1"})
    out = capsys.readouterr().out
    assert "Couldn't keep a second copy of this robot's sign-in" in out and "cred-1" not in out
    assert _presents(robot) == "cred-1" and _presents(workspace.start()) == "cred-1"


class _Clock:
    """time for _wait_for_sign_in: sleep() moves it on; `at` = {second: what happens then}."""

    def __init__(self, at, end):
        self.now, self.at, self.end = 0, at, end

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds
        for when in [w for w in self.at if w <= self.now]:
            self.at.pop(when)()
        if self.now > self.end:
            raise SystemExit


@pytest.mark.parametrize("key", ["", None, "  "])
def test_without_key_and_sign_in_it_says_what_to_do_and_calls_nobody(workspace, capsys, key):
    robot = workspace.start(key=key)
    robot.transport.connect = MagicMock()
    with patch.object(engine_module.threading, "Thread") as thread:
        robot.connect()
    robot.transport.connect.assert_not_called()
    assert thread.call_args.kwargs["target"] == robot._wait_for_sign_in
    with patch("xparo.transports.django_ws.requests.post") as post:
        assert robot.private_send("{}", command_for="rest") is False  # the heartbeat
    post.assert_not_called()

    with patch.object(engine_module, "time", _Clock({}, end=125)), pytest.raises(SystemExit):
        robot._wait_for_sign_in()
    out = capsys.readouterr().out
    assert out.count("has not signed in to project proj-a yet") == 3  # at once, after one minute, after two
    assert "xparo_secret_key:=<your secret key>" in out and "overloaded" not in out


def test_it_connects_by_itself_once_a_sign_in_is_saved(workspace, capsys):
    robot = workspace.start()
    other = workspace.start(key="k")
    clock = _Clock({12: lambda: other.on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-1"})}, end=60)
    with patch.object(engine_module, "time", clock), \
            patch("xparo.engine.DjangoWsTransport.connect", autospec=True) as connect:
        robot._wait_for_sign_in()
    connect.assert_called_once_with(robot.transport)
    assert _presents(robot) == "cred-1" and robot._using_persisted_credential is True
    assert "connecting" in capsys.readouterr().out


@pytest.mark.parametrize("start", [dict(key="k"), dict(connection_type="offline"), dict(xparo_transport="tethered_tcp")])
def test_who_has_a_key_or_needs_none_starts_as_before(workspace, start):
    robot = workspace.start(**start)
    robot.transport = MagicMock()
    robot.connect()
    robot.transport.connect.assert_called_once()


def test_a_refused_sign_in_without_a_key_keeps_trying_the_sign_in(workspace, capsys):
    """Key frozen, robot retired, or its sign-in reset, and no key in the command (later starts don't need one): the robot fell
    back to an empty key, which the server answers with 500: "overloaded", for ever, also after the key was unfrozen."""
    workspace.start(key="k").on_ws_message("ws", {"ROBOT_CREDENTIAL": "cred-1"})
    robot = workspace.start()
    transport = robot.transport
    transport.close = MagicMock()
    refused = MagicMock(status_code=403)
    with patch("xparo.engine.DjangoWsTransport") as another:
        transport.on_ws_error(None, refused)
        transport.on_ws_error(None, refused)  # its own loop goes on, 5 s, 10 s ... 60 s apart
    another.assert_not_called()
    transport.close.assert_not_called()
    assert robot.transport is transport and _presents(robot) == "cred-1"
    out = capsys.readouterr().out
    assert out.count("start it once with xparo_secret_key:=<your secret key>") == 1
    assert out.count("rejected this robot's own credential") == 2 and "overloaded" not in out
