"""(ST1, F8) The robot tells the website whether it runs against a simulator: "sim" in ROBOT_HEARTBEAT (only when
known), data["sim"] in the robot info (only when True), and an immediate heartbeat when sim_link decides sim mode.

The website labels such a robot "Simulated" and never books it as an ad screen (apps/ads). No browser is ever opened:
the SimLinks here get a fake opener and desktop (as in test_sim_link.py)."""
import json
import threading
import time
from unittest.mock import patch

import pytest

from xparo import sim_link
from xparo.sim_link import SimLink


@pytest.fixture(autouse=True)
def no_real_browser(monkeypatch):
    for name in ('DISPLAY', 'WAYLAND_DISPLAY'):
        monkeypatch.delenv(name, raising=False)

    def refuse(*args, **kwargs):
        raise AssertionError('a test tried to open a real browser')
    monkeypatch.setattr(sim_link, 'open_url', refuse)   # (sim_link opens browsers only through open_url; the robot info
                                                        # itself runs uname / lsusb / git, so subprocess stays real)


def _make_engine():
    from xparo.engine import Engine
    return Engine("secret", "proj-sim-state-test", connection_type="offline")


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeGraph:
    def __init__(self, sim_time):
        self.sim_time = sim_time

    def publishers(self, topic):
        return [('robot_state_publisher', '/')] if topic == '/robot_description' else []

    def use_sim_time(self, name, namespace, timeout=None):
        return self.sim_time

    def clock_ticks(self, seconds=None):
        return False


def _link(tmp_path, mode='auto', graph=None, on_decided=None):
    return SimLink(mode, 'false', '', str(tmp_path / 'state'), graph=graph, log=lambda m: None, clock=Clock(),
                   opener=lambda url: False, desktop=lambda: 'test', run_id=lambda: 'boot:1:2', on_decided=on_decided)


def _info(engine):
    sent = []
    with patch('xparo.database.detect_connectivity', return_value={}), \
         patch('xparo.database.requests.get', side_effect=__import__('requests').RequestException("offline")), \
         patch.object(engine.local_database, 'get_best_ip', return_value=("10.0.0.5", "lan")), \
         patch.object(engine.local_database, 'trigger_log_update'):
        engine.local_database.send_robot_info(sent.append)
    return json.loads(sent[0])["ADD_robots_info"]["data"]


def test_heartbeat_has_no_sim_before_sim_link_is_set_up():
    engine = _make_engine()
    beat = engine._build_heartbeat_payload()["ROBOT_HEARTBEAT"]
    assert "sim" not in beat
    assert engine.sim_state() is None
    assert "sim" not in _info(engine)


def test_heartbeat_says_not_simulated_when_sim_link_is_off():
    engine = _make_engine()
    assert engine.setup_sim_link(mode="false") is None
    assert engine._build_heartbeat_payload()["ROBOT_HEARTBEAT"]["sim"] is False
    assert "sim" not in _info(engine)


def test_heartbeat_and_info_say_simulated_in_sim_mode(tmp_path):
    engine = _make_engine()
    engine._sim_link_set_up = True
    engine.sim_link = _link(tmp_path, mode='true')
    assert "sim" not in engine._build_heartbeat_payload()["ROBOT_HEARTBEAT"]      # not decided yet: unknown
    engine.sim_link.step()
    assert engine.sim_link.sim is True
    assert engine._build_heartbeat_payload()["ROBOT_HEARTBEAT"]["sim"] is True
    assert _info(engine)["sim"] is True


def test_wall_time_robot_reports_not_simulated(tmp_path):
    engine = _make_engine()
    engine._sim_link_set_up = True
    engine.sim_link = _link(tmp_path, graph=FakeGraph(False))
    engine.sim_link.step()
    assert engine.sim_link.sim is False
    assert engine._build_heartbeat_payload()["ROBOT_HEARTBEAT"]["sim"] is False
    assert "sim" not in _info(engine)


def test_sim_link_tells_once_when_decided(tmp_path):
    told = []
    link = _link(tmp_path, graph=FakeGraph(True), on_decided=told.append)
    link.step()
    link.step()
    assert told == [True]
    told2 = []
    link2 = _link(tmp_path, graph=FakeGraph(False), on_decided=told2.append)
    link2.step()
    assert told2 == [False]


def test_a_failing_listener_never_stops_sim_link(tmp_path):
    def boom(sim):
        raise RuntimeError('website down')
    link = _link(tmp_path, mode='true', on_decided=boom)
    assert link.step() == 'sim' or link.sim is True
    assert link.sim is True


def _beats_done(timeout=5.0):
    """The immediate sim heartbeat goes out on a short daemon thread: wait for it."""
    deadline = time.monotonic() + timeout
    for t in [t for t in threading.enumerate() if t.name == "xparo-sim-beat"]:
        t.join(max(0.0, deadline - time.monotonic()))


def test_engine_sends_a_heartbeat_with_sim_at_once(tmp_path):
    engine = _make_engine()
    sent = []
    engine.private_send = lambda message, command_for=None: sent.append((json.loads(message), command_for))
    engine._sim_link_set_up = True
    engine.sim_link = _link(tmp_path, mode='true', on_decided=engine._on_sim_decided)
    engine.sim_link.step()
    _beats_done()
    assert sent and sent[0][1] == "rest"
    beat = sent[0][0]["ROBOT_HEARTBEAT"]
    assert beat["sim"] is True and beat["device_id"] == engine.local_database.unique_id


def test_a_slow_website_never_holds_sim_link(tmp_path):
    # (review N2) the heartbeat is a REST post with no timeout: it must not run on SimLink's own thread
    engine = _make_engine()
    release, sent = threading.Event(), []

    def slow(message, command_for=None):
        release.wait(5)
        sent.append(message)
    engine.private_send = slow
    engine._sim_link_set_up = True
    engine.sim_link = _link(tmp_path, mode='true', on_decided=engine._on_sim_decided)
    t0 = time.monotonic()
    engine.sim_link.step()
    assert time.monotonic() - t0 < 1.0 and not sent
    release.set()
    _beats_done()
    assert len(sent) == 1


def test_engine_sim_heartbeat_failure_is_quiet(tmp_path):
    engine = _make_engine()

    def broken(message, command_for=None):
        raise OSError('no network')
    engine.private_send = broken
    engine._on_sim_decided(True)               # must not raise
    _beats_done()


def test_setup_sim_link_passes_the_listener(tmp_path, monkeypatch):
    engine = _make_engine()
    made = {}

    class Recorder:
        def __init__(self, *args, **kwargs):
            made.update(kwargs)
            made['state_while_made'] = engine.sim_state()   # (review N3) not "false" before the link exists
            self.sim = None

        def start(self):
            pass
    monkeypatch.setattr(sim_link, 'SimLink', Recorder)
    engine.setup_sim_link(mode="true")
    assert made.get('on_decided') == engine._on_sim_decided
    assert made['state_while_made'] is None
    assert engine.sim_state() is None                    # a link that has not decided yet: unknown
