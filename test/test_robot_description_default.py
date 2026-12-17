"""The robot model from /robot_description by default (xparo_urdf:=auto), quietly, and launch values that stay text.

- every off word turns the sync off; auto in any case is auto
- the default is quiet on a project that takes no robot models: one line for the website's 404, nothing about the
  model itself (held until the website has taken a model of this project), no network-error lines before that
- the website's answers reach listeners (sim_link reads world_url there); hurry() drops the connect jitter
- the engine: off / tethered / the robot_description topic
- the node: xparo_urdf defaults to auto through a text parameter; the sim parameters; the setup order
- the launch: xparo_urdf:=off (false, true, 0, '') arrives as the text it was (WF1 F1, the xparo_ads_display bug
  class), use_sim_time:= arrives as xparo_sim and never as the node's own use_sim_time
"""
import json
import os

import pytest

from xparo import urdf_sync
from xparo.urdf_sync import Packages, UrdfSync

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..'))
SITE = 'http://127.0.0.1:8771'
WORLD = SITE + '/world/xw-proj?avatar=a1'
# a robot_state_publisher description whose only mesh is relative: left out in auto mode (nothing to be relative to)
DESCRIPTION = ('<robot name="tb"><link name="base"><visual><geometry><mesh filename="meshes/body.stl"/></geometry>'
               '</visual></link></robot>')


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class Response:
    def __init__(self, status, body=None):
        self.status_code, self._body, self.headers = status, body, {}

    def json(self):
        if self._body is None:
            raise ValueError('no json')
        return self._body


class Site:
    """Scripted answers, in order."""

    def __init__(self, *answers):
        self.answers, self.calls = list(answers), []

    def post(self, url, json=None, data=None, files=None, headers=None, timeout=None, allow_redirects=None):
        self.calls.append(url.rsplit('/', 1)[-1])
        answer = self.answers.pop(0)
        if isinstance(answer, Exception):
            raise answer
        return answer


def upload(world_url=WORLD):
    """offer -> upload the URDF, file -> stored, commit -> applied (with world_url)."""
    return [Response(200, {'status': 'upload', 'sync': 's1', 'need': ['urdf/tb.urdf'], 'avatar_id': 'a1'}),
            Response(201, {'file': {'path': 'urdf/tb.urdf'}}),
            Response(200, dict({'status': 'applied', 'avatar_id': 'a1', 'version': 1},
                               **({'world_url': world_url} if world_url else {})))]


def make(tmp_path, site, spec='auto', logs=None, clock=None):
    sync = UrdfSync(spec, '', str(tmp_path / 'state'), base_url=SITE, auth=lambda: 'RobotToken t',
                    packages=Packages(shares={}), session=site, clock=clock or Clock(), rng=lambda: 0.5,
                    log=(logs.append if logs is not None else lambda m: None))
    return sync


# ------------------------------------------------------------------ the words

def test_off_words_and_auto():
    for word in ('', '  ', None, 'off', 'OFF', ' false ', 'False', 'none', 'None', '0'):
        assert urdf_sync.is_off(word), word
        assert urdf_sync.resolve_source(word, Packages(shares={})) is None
    for word in ('auto', 'Auto', ' AUTO '):
        assert urdf_sync.is_auto(word) and not urdf_sync.is_off(word)
        assert urdf_sync.resolve_source(word, Packages(shares={})) == urdf_sync.AUTO
    assert not urdf_sync.is_off('/opt/robot.urdf') and not urdf_sync.is_auto('/opt/robot.urdf')


# ------------------------------------------------------------------ quiet by default

def test_a_project_without_robot_models_hears_one_line(tmp_path):
    site, clock, logs, heard = Site(Response(404), Response(404)), Clock(), [], []
    sync = make(tmp_path, site, logs=logs, clock=clock)
    sync.add_listener(lambda result, body: heard.append((result, body)))
    sync.kick(jitter=False)
    sync.on_robot_description(DESCRIPTION)
    assert sync.step() == 'not_found' and site.calls == ['offer']
    assert len(logs) == 1
    assert '404' in logs[0] and 'xparo_urdf:=off' in logs[0] and 'beta' not in logs[0].lower()
    assert 'Left out' not in ''.join(logs)                     # nothing about a model nobody asked to send
    assert heard == [('not_found', {})]
    clock.t += 24 * 3600
    assert sync.step() == 'not_found' and len(logs) == 1     # a day later: asked again, still one line


def test_lines_about_the_model_wait_until_the_website_takes_models(tmp_path):
    site, logs, heard = Site(*upload()), [], []
    sync = make(tmp_path, site, logs=logs)
    sync.add_listener(lambda result, body: heard.append((result, body.get('world_url'))))
    sync.kick(jitter=False)
    sync.on_robot_description(DESCRIPTION)
    assert sync.step() == 'applied' and site.calls == ['offer', 'file', 'commit']
    left_out = [i for i, m in enumerate(logs) if 'Left out of the robot model: meshes/body.stl' in m]
    synced = [i for i, m in enumerate(logs) if 'synced' in m]
    assert len(left_out) == 1 and synced and left_out[0] < synced[0]
    assert heard == [('upload', None), ('applied', WORLD)]


def test_network_errors_are_not_printed_before_the_website_took_a_model(tmp_path):
    import requests
    site, clock, logs = Site(requests.ConnectionError('down'), *upload(), requests.ConnectionError('down')), Clock(), []
    sync = make(tmp_path, site, logs=logs, clock=clock)
    sync.kick(jitter=False)
    sync.on_robot_description(DESCRIPTION)
    assert sync.step() == 'offline' and logs == []
    clock.t = sync._retry_at
    assert sync.step() == 'applied'
    sync.on_robot_description(DESCRIPTION.replace('tb', 'tb2'))
    assert sync.step() == 'offline'
    assert 'Could not reach the website' in logs[-1]           # now this project takes models: said


def test_a_model_acknowledged_in_an_earlier_run_is_not_quiet(tmp_path):
    (tmp_path / 'state').mkdir()
    (tmp_path / 'state' / 'urdf_sync.json').write_text(json.dumps({'hash': 'x', 'avatar_id': 'a1'}))
    logs = []
    sync = make(tmp_path, Site(), logs=logs)
    sync.kick(jitter=False)
    sync.on_robot_description('<robot name="x"><link></robot>')
    assert sync.step() == 'error' and any('not valid XML' in m for m in logs)


def test_a_file_path_logs_as_before(tmp_path):
    urdf = tmp_path / 'tb.urdf'
    urdf.write_text(DESCRIPTION)
    logs = []
    sync = make(tmp_path, Site(Response(404)), spec=str(urdf), logs=logs)
    sync.kick(jitter=False)
    assert sync.step() == 'not_found'
    assert any('Left out of the robot model: meshes/body.stl: file not found' in m for m in logs)   # said at once
    assert any(m.endswith('The website did not take the robot model for this project (404). Trying again in 24 '
                          'hours.') for m in logs)


def test_answers_reach_listeners(tmp_path):
    site, heard = Site(Response(200, {'status': 'same', 'avatar_id': 'a1', 'version': 3, 'world_url': WORLD}),
                       Response(200, {'status': 'paused', 'reason': 'paused', 'message': 'off'})), []
    clock = Clock()
    sync = make(tmp_path, site, clock=clock)
    sync.add_listener(lambda result, body: heard.append((result, body.get('world_url'))))
    sync.add_listener(lambda result, body: 1 / 0)              # a broken listener never stops the sync
    sync.kick(jitter=False)
    sync.on_robot_description(DESCRIPTION)
    assert sync.step() == 'same'
    clock.t += urdf_sync.ACKED_RECHECK_S + 1
    assert sync.step() == 'paused'
    assert heard == [('same', WORLD), ('paused', None)]


def test_hurry_drops_the_connect_jitter(tmp_path):
    clock, urdf = Clock(), tmp_path / 'tb.urdf'
    urdf.write_text('<robot name="tb"><link name="base"/></robot>')
    sync = make(tmp_path, Site(*upload()), spec=str(urdf), clock=clock)
    sync.kick()                                                # rng 0.5: 30 s from now
    assert sync.step() == 'idle'
    sync.hurry()
    assert sync.step() == 'applied'
    sync.kick()                                                # a reconnect after hurry(): no jitter either
    assert sync._kick_at == clock.t


# ------------------------------------------------------------------ the engine

def _engine(tmp_path):
    from xparo.engine import Engine
    engine = Engine('secret', 'proj-rd-test', connection_type='offline')
    engine.tmp_folder = str(tmp_path)
    return engine


class FakeNode:
    def __init__(self):
        self.topics = []

    def create_subscription(self, msg_type, topic, callback, qos):
        self.topics.append(topic)
        return object()


def test_engine_off_words(tmp_path):
    engine = _engine(tmp_path)
    for word in ('off', 'OFF', ' false ', 'none', '0', 'False'):
        assert engine.setup_urdf_sync(word, node=FakeNode()) is None and engine.urdf_sync is None


def test_engine_subscribes_to_the_robot_description_topic(tmp_path):
    pytest.importorskip('rclpy')
    engine = _engine(tmp_path)
    for topic, expected in ((None, '/robot_description'), ('', '/robot_description'),
                            ('/r1/robot_description', '/r1/robot_description')):
        node = FakeNode()
        sync = engine.setup_urdf_sync('auto', node=node, topic=topic)
        try:
            assert node.topics == [expected] and sync.quiet
        finally:
            sync.stop()


def test_tethered_default_is_silent_and_a_named_file_still_says_so(tmp_path, capsys):
    engine = _engine(tmp_path)
    engine.transport = type('TetheredTcpTransport', (), {})()
    capsys.readouterr()                                        # the engine's own start lines
    assert engine.setup_urdf_sync('auto', node=FakeNode()) is None
    assert capsys.readouterr().out == ''
    assert engine.setup_urdf_sync(str(tmp_path / 'robot.urdf')) is None
    assert 'tethered link has no website' in capsys.readouterr().out


# ------------------------------------------------------------------ the node

def test_the_node_defaults_to_auto_and_sets_up_in_order():
    source = open(os.path.join(PKG, 'xparo', 'xparo_ros.py'), encoding='utf-8').read()
    assert 'declare_text_parameter(self, "xparo_urdf", xparo_config.get("xparo_urdf", "auto"))' in source
    for name, default in (('xparo_sim', '"auto"'), ('xparo_open_browser', '"auto"'), ('xparo_task', '""'),
                          ('xparo_robot_description_topic', '"/robot_description"')):
        assert f'"{name}"' in source and f'xparo_config.get("{name}", {default})' in source
    assert 'self.declare_parameter("use_sim_time"' not in source
    init = source.index('super().__init__("xparo")')
    assert init < source.index('keep_wall_time(self') < source.index('self.create_timer(')
    assert source.index('setup_urdf_sync(') < source.index('setup_sim_link(') < source.index(
        'self.xparo_engine.connect()')


def test_text_parameters_take_bools_and_numbers(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    from rclpy.parameter import Parameter
    from xparo import node_params
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    context = rclpy.Context()
    rclpy.init(context=context)
    node = rclpy.create_node('text_params_under_test', context=context, parameter_overrides=[
        Parameter('xparo_urdf', value=False), Parameter('xparo_sim', value=True), Parameter('xparo_task', value=7)])
    try:
        from rcl_interfaces.msg import ParameterDescriptor
        if not hasattr(ParameterDescriptor(), 'dynamic_typing'):
            pytest.skip('ROS 2 Foxy: no dynamic typing')
        assert node_params.declare_text_parameter(node, 'xparo_urdf', 'auto') == 'False'
        assert urdf_sync.is_off('False')
        assert node_params.declare_text_parameter(node, 'xparo_sim', 'auto') == 'True'
        assert node_params.declare_text_parameter(node, 'xparo_task', '') == '7'
        assert node_params.declare_text_parameter(node, 'xparo_open_browser', 'auto') == 'auto'   # no override
        result = node.set_parameters([Parameter('xparo_open_browser', value='false')])[0]
        assert result.successful is False and 'read-only' in result.reason
    finally:
        node.destroy_node()
        rclpy.shutdown(context=context)


# ------------------------------------------------------------------ the launch

@pytest.fixture
def launch(tmp_path, monkeypatch):
    pytest.importorskip('launch_ros')
    import importlib.util
    spec = importlib.util.spec_from_file_location('xparo_launch_rd_test', os.path.join(PKG, 'launch', 'xparo_launch.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'get_package_share_directory', lambda pkg: str(tmp_path))
    return module.generate_launch_description()


def _evaluate(description, **arguments):
    """The xparo node's parameters as the launch hands them over, for `name:=value` arguments."""
    from launch import LaunchContext
    from launch_ros.actions import Node
    from launch_ros.utilities import evaluate_parameters
    context = LaunchContext()
    for name, value in arguments.items():
        context.launch_configurations[name] = value
    node = next(e for e in description.entities if isinstance(e, Node)
                and getattr(e, 'node_executable', getattr(e, '_Node__node_executable', None)) == 'xparo_ros')
    out = {}
    for params in evaluate_parameters(context, node._Node__parameters):
        out.update(params)
    return out


def test_the_launch_defaults(launch):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    declared = {e.name: e for e in launch.entities if isinstance(e, DeclareLaunchArgument)}
    defaults = {name: perform_substitutions(LaunchContext(), declared[name].default_value)
                for name in ('xparo_urdf', 'xparo_urdf_args', 'xparo_robot_description_topic', 'use_sim_time',
                             'xparo_open_browser', 'xparo_task')}
    assert defaults == {'xparo_urdf': 'auto', 'xparo_urdf_args': '', 'use_sim_time': 'auto',
                        'xparo_robot_description_topic': '/robot_description', 'xparo_open_browser': 'auto',
                        'xparo_task': ''}
    params = _evaluate(launch)
    assert params['xparo_urdf'] == 'auto' and params['xparo_sim'] == 'auto' and params['xparo_task'] == ''
    assert params['xparo_open_browser'] == 'auto'
    assert params['xparo_robot_description_topic'] == '/robot_description'
    assert 'use_sim_time' not in params                          # the xparo node stays on wall time


@pytest.mark.parametrize('value', ['off', 'false', 'False', 'true', 'none', '0', '1', ''])
def test_launch_values_arrive_as_text(launch, value):
    params = _evaluate(launch, xparo_urdf=value, xparo_urdf_args=value, use_sim_time=value,
                       xparo_open_browser=value, xparo_task=value)
    for name in ('xparo_urdf', 'xparo_urdf_args', 'xparo_sim', 'xparo_open_browser', 'xparo_task'):
        assert params[name] == value and isinstance(params[name], str), name
    assert 'use_sim_time' not in params


def test_use_sim_time_true_is_sim_mode_not_the_nodes_clock(launch):
    params = _evaluate(launch, use_sim_time='true', xparo_task='Patrol A')
    assert params['xparo_sim'] == 'true' and params['xparo_task'] == 'Patrol A' and 'use_sim_time' not in params
