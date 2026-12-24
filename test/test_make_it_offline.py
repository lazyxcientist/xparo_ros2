"""OW2 (founder 2026-12-20): make_it_offline:=true -- the XPARO World page downloads the map around the robot's spawn on
its first load and goes Private there.

- the launch: make_it_offline (default "false") arrives at the node as the text xparo_make_it_offline, never as a bool
- the node: xparo_make_it_offline is a text parameter (also from ~/xparo_config.json), handed to setup_sim_link
- the engine: setup_sim_link(offline=...) reaches SimLink; the heartbeat says "make_it_offline" once it is known
- the link: world_link(..., offline=True) ends in &offline=1 (after ros=1 and the task); SimLink opens that link
"""
import os

import pytest

from xparo import sim_link
from xparo.sim_link import SimLink, parse_offline, world_link

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..'))
SITE = 'http://127.0.0.1:8766'
WORLD = SITE + '/world/xw-proj?avatar=a1'


@pytest.fixture(autouse=True)
def no_real_browser(monkeypatch):
    for name in ('DISPLAY', 'WAYLAND_DISPLAY'):
        monkeypatch.delenv(name, raising=False)

    def refuse(*args, **kwargs):
        raise AssertionError('a test tried to open a real browser')
    monkeypatch.setattr(sim_link, 'open_url', refuse)


# ------------------------------------------------------------------ the link

def test_the_words():
    for word in ('true', 'TRUE', ' 1 ', 'yes', 'on', True):
        assert parse_offline(word) is True, word
    for word in ('false', '', None, '0', 'no', 'off', 'auto', 'maybe', False):
        assert parse_offline(word) is False, word


def test_world_link_asks_for_offline_last():
    assert world_link(WORLD, '', SITE) == WORLD + '&ros=1'                       # the default: as before
    assert world_link(WORLD, '', SITE, offline=False) == WORLD + '&ros=1'
    assert world_link(WORLD, '', SITE, offline=True) == WORLD + '&ros=1&offline=1'
    assert world_link(WORLD, 'Patrol A', SITE, offline=True) == WORLD + '&ros=1&task=Patrol%20A&offline=1'
    assert world_link(SITE + '/world/xw-proj#here', '', SITE, offline=True) == SITE + '/world/xw-proj?ros=1&offline=1#here'
    assert world_link('https://elsewhere.example/world/x', '', SITE, offline=True) is None   # still only its own site


class Sync:
    """What SimLink reads of the robot-model sync: the website's world_url."""

    def __init__(self, url):
        self.world_url, self.no_link = url, None

    def add_listener(self, fn):
        fn({'world_url': self.world_url})

    def hurry(self):
        pass


def _opened(tmp_path, offline):
    opened = []
    link = SimLink('true', 'auto', '', str(tmp_path / 'state'), sync=None, base_url=SITE, log=lambda m: None,
                   opener=lambda url: opened.append(url) or True, desktop=lambda: None, run_id=lambda: 'boot:1:2',
                   offline=offline)
    link.url = WORLD                          # the website's answer (urdf_sync's listener sets it)
    link.sim, link.sim_since = True, -1e9     # sim mode decided long ago (no /clock check: no graph)
    link.step()
    return link, opened


def test_sim_link_opens_the_offline_link(tmp_path):
    link, opened = _opened(tmp_path, 'true')
    assert link.offline is True
    assert opened == [WORLD + '&ros=1&offline=1']
    link, opened = _opened(tmp_path / 'b', 'false')
    assert link.offline is False and opened == [WORLD + '&ros=1']


# ------------------------------------------------------------------ the engine

def _make_engine():
    from xparo.engine import Engine
    return Engine('secret', 'proj-offline-test', connection_type='offline')


def test_the_heartbeat_says_make_it_offline_once_known():
    engine = _make_engine()
    assert 'make_it_offline' not in engine._build_heartbeat_payload()['ROBOT_HEARTBEAT']    # not set up yet: unknown
    engine.setup_sim_link(mode='false', offline='true')
    assert engine._build_heartbeat_payload()['ROBOT_HEARTBEAT']['make_it_offline'] is True
    engine = _make_engine()
    engine.setup_sim_link(mode='false')
    assert engine._build_heartbeat_payload()['ROBOT_HEARTBEAT']['make_it_offline'] is False


def _info(engine):
    import json
    from unittest.mock import patch
    sent = []
    with patch('xparo.database.detect_connectivity', return_value={}), \
         patch('xparo.database.requests.get', side_effect=__import__('requests').RequestException('offline')), \
         patch.object(engine.local_database, 'get_best_ip', return_value=('10.0.0.5', 'lan')), \
         patch.object(engine.local_database, 'trigger_log_update'):
        engine.local_database.send_robot_info(sent.append)
    return json.loads(sent[0])['ADD_robots_info']['data']


def test_the_robot_info_keeps_it_too():
    """The robot info replaces the robot's data on the website as a whole: it carries make_it_offline like "sim", so a
    reconnect does not drop it until the next heartbeat."""
    engine = _make_engine()
    assert 'make_it_offline' not in _info(engine)
    engine.setup_sim_link(mode='false', offline='true')
    assert _info(engine)['make_it_offline'] is True
    engine.setup_sim_link(mode='false', offline='false')
    assert 'make_it_offline' not in _info(engine)


def test_setup_sim_link_hands_offline_to_the_link(monkeypatch):
    engine = _make_engine()
    made = {}

    class Recorder:
        def __init__(self, *args, **kwargs):
            made.update(kwargs)
            self.sim = None

        def start(self):
            pass
    monkeypatch.setattr(sim_link, 'SimLink', Recorder)
    engine.setup_sim_link(mode='true', offline='yes')
    assert made.get('offline') is True
    engine.setup_sim_link(mode='true')
    assert made.get('offline') is False


# ------------------------------------------------------------------ the node and the launch

def test_the_node_declares_it_as_text_and_hands_it_over():
    source = open(os.path.join(PKG, 'xparo', 'xparo_ros.py'), encoding='utf-8').read()
    assert 'self, "xparo_make_it_offline", xparo_config.get("xparo_make_it_offline", "false"))' in source
    assert 'declare_text_parameter(\n            self, "xparo_make_it_offline"' in source
    call = source[source.index('self.xparo_engine.setup_sim_link('):source.index('self.xparo_engine.connect()')]
    assert 'offline=self.xparo_make_it_offline' in call


@pytest.fixture
def launch(tmp_path, monkeypatch):
    pytest.importorskip('launch_ros')
    import importlib.util
    spec = importlib.util.spec_from_file_location('xparo_launch_ow2_test', os.path.join(PKG, 'launch', 'xparo_launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda pkg: str(tmp_path))
    return module.generate_launch_description


def _evaluate(make, **arguments):
    """The xparo node's parameters with these launch arguments, from a new launch description (launch_ros caches a
    ParameterValue's value at its first evaluation)."""
    from launch import LaunchContext
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    description = make()
    context = LaunchContext()
    for name, value in arguments.items():
        context.launch_configurations[name] = value
    node = next(e for e in description.entities if isinstance(e, Node)
                and getattr(e, 'node_executable', getattr(e, '_Node__node_executable', None)) == 'xparo_ros')
    out = {}
    for params in evaluate_parameters(context, node._Node__parameters):
        out.update(params)
    return out


def test_the_launch_argument(launch):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    declared = {e.name: e for e in launch().entities if isinstance(e, DeclareLaunchArgument)}
    assert perform_substitutions(LaunchContext(), declared['make_it_offline'].default_value) == 'false'
    assert 'offline' in declared['make_it_offline'].description.lower()
    assert _evaluate(launch)['xparo_make_it_offline'] == 'false'
    for value in ('true', 'True', 'false', '1', ''):
        params = _evaluate(launch, make_it_offline=value)
        assert params['xparo_make_it_offline'] == value and isinstance(params['xparo_make_it_offline'], str), value
        assert 'make_it_offline' not in params
