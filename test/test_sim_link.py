"""xparo/sim_link.py -- sim mode (XPARO World as the simulator) and opening the project's World link once per launch.

No browser is ever opened here: every SimLink gets a fake opener, the module's own open_url and subprocess.Popen are
replaced by ones that fail the test, and DISPLAY / WAYLAND_DISPLAY are removed. The ROS adapter (RosGraph,
keep_wall_time) runs against real rclpy nodes on a ROS domain of its own (skipped without rclpy).
"""
import json
import os
import subprocess
import threading
import time

import pytest

from xparo import sim_link
from xparo.sim_link import SimLink

SITE = 'http://127.0.0.1:8771'
WORLD = SITE + '/world/xw-proj?avatar=a1'
REAL_OPEN_URL = sim_link.open_url          # tested with fakes only (test_open_url_is_detached_...)


@pytest.fixture(autouse=True)
def no_real_browser(monkeypatch):
    for name in ('DISPLAY', 'WAYLAND_DISPLAY'):
        monkeypatch.delenv(name, raising=False)

    def refuse(*args, **kwargs):
        raise AssertionError('a test tried to open a real browser')
    monkeypatch.setattr(sim_link, 'open_url', refuse)
    monkeypatch.setattr(sim_link.subprocess, 'Popen', refuse)


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeGraph:
    def __init__(self):
        self.pubs = {}            # topic -> [(name, namespace)]
        self.sim_time = {}        # node name -> True / False / None (no answer)
        self.ticks = False
        self.asked = []

    def publishers(self, topic):
        return list(self.pubs.get(topic, []))

    def use_sim_time(self, name, namespace, timeout=None):
        self.asked.append((name, namespace))
        return self.sim_time.get(name)

    def clock_ticks(self, seconds=None):
        return self.ticks


class FakeSync:
    def __init__(self):
        self.listeners, self.hurried = [], 0

    def add_listener(self, listener):
        self.listeners.append(listener)

    def hurry(self):
        self.hurried += 1

    def answer(self, result, body=None):
        for listener in self.listeners:
            listener(result, body or {})


class Opener:
    def __init__(self, result=True):
        self.urls, self.result = [], result

    def __call__(self, url):
        self.urls.append(url)
        if isinstance(self.result, Exception):
            raise self.result
        return self.result


def make(tmp_path, mode='auto', graph=None, sync=None, opener=None, desktop=None, run='boot:4242:777', task='',
         open_browser='auto', clock=None, logs=None, base=SITE):
    return SimLink(mode, open_browser, task, str(tmp_path / 'state'), graph=graph, sync=sync,
                   base_url=lambda: base, log=(logs.append if logs is not None else lambda m: None),
                   clock=clock or Clock(), opener=opener or Opener(), desktop=desktop or (lambda: None),
                   run_id=lambda: run)


def rsp(graph, sim_time=True, name='robot_state_publisher'):
    graph.pubs['/robot_description'] = [(name, '/')]
    graph.sim_time[name] = sim_time


def run_to_link(link, clock, sync, body=None):
    """Decides sim mode (when not yet), steps past the settle time and hands the website's answer over; returns
    the final result."""
    if link.sim is None:
        assert link.step() == 'settling'
    clock.t += sim_link.SETTLE_S
    sync.answer('applied', {'world_url': WORLD, 'avatar_id': 'a1'} if body is None else body)
    return link.step()


# ------------------------------------------------------------------ words, links, the launch, the desktop

def test_parameter_words():
    for word in ('', 'auto', 'AUTO', ' auto '):
        assert sim_link.parse_sim_mode(word) == sim_link.AUTO
    for word in ('true', 'True', '1', 'yes', 'on'):
        assert sim_link.parse_sim_mode(word) == sim_link.TRUE
    for word in ('false', 'False', '0', 'no', 'off', 'none'):
        assert sim_link.parse_sim_mode(word) == sim_link.FALSE
    assert sim_link.parse_sim_mode('maybe') is None
    assert sim_link.parse_open_browser('auto') == sim_link.AUTO
    assert sim_link.parse_open_browser('') == sim_link.AUTO
    for word in ('false', 'False', 'off', '0', 'no'):
        assert sim_link.parse_open_browser(word) == sim_link.FALSE


def test_world_link():
    assert sim_link.world_link(WORLD) == WORLD + '&ros=1'
    assert sim_link.world_link(SITE + '/world/xw-proj') == SITE + '/world/xw-proj?ros=1'
    assert sim_link.world_link(WORLD, 'pick & place/1') == WORLD + '&ros=1&task=pick%20%26%20place%2F1'
    assert sim_link.world_link(WORLD + '#robot', 't1') == WORLD + '&ros=1&task=t1#robot'
    assert sim_link.world_link(WORLD, base_url=SITE) == WORLD + '&ros=1'
    assert sim_link.world_link('https://XPARO.in/world/p?avatar=1', base_url='https://xparo.in') \
        == 'https://XPARO.in/world/p?avatar=1&ros=1'
    assert sim_link.world_link('/world/xw-proj?avatar=a1', base_url=SITE) == WORLD + '&ros=1'   # a path: own host
    # never anything but an http(s) link on the robot's own website
    for bad in ('https://evil.example/world/p', '//evil.example/world/p', 'file:///etc/passwd',
                'javascript:alert(1)', 'http://127.0.0.1:8771/world/p\nX', SITE + '/w x', '', None,
                SITE + '/world/' + 'a' * 2000):
        assert sim_link.world_link(bad, base_url=SITE) is None, bad
    assert sim_link.world_link('/world/p') is None             # a path with no website to be on


def test_world_link_takes_www_and_loopback_names_as_the_same_site():
    """The website's BASE_URL and the robot's own address may differ by a www. prefix, or localhost vs 127.0.0.1."""
    assert sim_link.world_link('https://www.xparo.in/world/p?avatar=1', base_url='https://xparo.in') \
        == 'https://www.xparo.in/world/p?avatar=1&ros=1'
    assert sim_link.world_link('https://xparo.in/world/p?avatar=1', base_url='https://www.xparo.in') \
        == 'https://xparo.in/world/p?avatar=1&ros=1'
    assert sim_link.world_link('http://localhost:8772/world/p?avatar=1', base_url='http://127.0.0.1:8772') \
        == 'http://localhost:8772/world/p?avatar=1&ros=1'
    # still never another site: a local robot is not sent to the production website, nor to a look-alike
    for bad in ('https://xparo.in/world/p', 'https://wwwxparo.in/world/p', 'https://www.evil.example/world/p'):
        assert sim_link.world_link(bad, base_url='http://127.0.0.1:8000') is None, bad
    assert sim_link.world_link('https://xparo.in.evil.example/world/p', base_url='https://xparo.in') is None


def test_run_key_is_the_boot_the_parent_and_its_start_time(tmp_path):
    proc = tmp_path / 'proc'
    (proc / 'sys' / 'kernel' / 'random').mkdir(parents=True)
    (proc / 'sys' / 'kernel' / 'random' / 'boot_id').write_text('b00t-1\n')
    (proc / '4242').mkdir()
    fields = ['S', '1', '4242', '4242', '0', '-1', '4194560', '100', '0', '0', '0', '5', '3', '0', '0', '20', '0',
              '4', '0', '987654', '1000']
    (proc / '4242' / 'stat').write_text('4242 (ros2) launch) ' + ' '.join(fields) + '\n')   # a ')' in the name
    assert sim_link.run_key(str(proc), getppid=lambda: 4242) == 'b00t-1:4242:987654'
    assert sim_link.run_key(str(proc), getppid=lambda: 7) == 'b00t-1:7:-'           # the parent's start unknown
    assert sim_link.run_key(str(tmp_path / 'none'), getppid=lambda: 7) == '-:7:-'
    if os.path.exists('/proc/sys/kernel/random/boot_id'):                            # this machine (Linux)
        boot, ppid, start = sim_link.run_key().split(':')
        assert boot != '-' and ppid == str(os.getppid()) and start.isdigit()


def test_desktop_matrix():
    def reason(env, euid=1000, files=(), osrelease='6.8.0-generic', platform='linux'):
        return sim_link.no_desktop_reason(env, euid, exists=lambda p: p in files, read=lambda p: osrelease,
                                          platform=platform)
    assert reason({'DISPLAY': ':0'}) is None
    assert reason({'WAYLAND_DISPLAY': 'wayland-0'}) is None
    assert 'no desktop' in reason({})
    assert 'SSH' in reason({'DISPLAY': 'localhost:10.0', 'SSH_CONNECTION': '1.2.3.4 5 6.7.8.9 22'})
    assert 'SSH' in reason({'DISPLAY': ':0', 'SSH_TTY': '/dev/pts/3'})
    assert 'root' in reason({'DISPLAY': ':0'}, euid=0)
    assert 'container' in reason({'DISPLAY': ':0'}, files=('/.dockerenv',))
    assert 'container' in reason({'DISPLAY': ':0'}, files=('/run/.containerenv',))
    assert 'container' in reason({'DISPLAY': ':0', 'container': 'podman'})
    assert 'WSL' in reason({'DISPLAY': ':0', 'WSL_DISTRO_NAME': 'Ubuntu'})
    assert 'WSL' in reason({'DISPLAY': ':0'}, osrelease='5.15.153.1-microsoft-standard-WSL2')
    assert reason({}, platform='darwin') is None                 # macOS: no DISPLAY needed


def test_open_url_is_detached_and_never_a_console_browser():
    started = []

    class Process:
        def __init__(self, args, **kwargs):
            started.append((args, kwargs))

        def wait(self):
            return 0
    assert REAL_OPEN_URL(WORLD, which=lambda exe: '/usr/bin/' + exe, popen=Process, platform='linux')
    args, kwargs = started[0]
    assert args == ['/usr/bin/xdg-open', WORLD]
    assert kwargs['start_new_session'] is True and kwargs['close_fds'] is True
    assert kwargs['stdin'] is kwargs['stdout'] is kwargs['stderr'] is subprocess.DEVNULL
    assert REAL_OPEN_URL(WORLD, which=lambda exe: '/usr/bin/' + exe, popen=Process, platform='darwin')
    assert started[1][0] == ['/usr/bin/open', WORLD]
    # Linux without xdg-open: nothing (Python's webbrowser could run lynx in ros2 launch's terminal)
    called = []
    assert REAL_OPEN_URL(WORLD, which=lambda exe: None, popen=Process, platform='linux',
                             browser_open=called.append) is False
    assert called == [] and len(started) == 2
    # elsewhere (Windows): Python's webbrowser, in a daemon thread
    done = threading.Event()
    assert REAL_OPEN_URL(WORLD, which=lambda exe: None, platform='win32',
                             browser_open=lambda url: (called.append(url), done.set()))
    assert done.wait(5) and called == [WORLD]


# ------------------------------------------------------------------ deciding sim mode

def test_robot_state_publisher_on_sim_time_opens_the_world_once(tmp_path):
    graph, sync, clock, logs, opener = FakeGraph(), FakeSync(), Clock(), [], Opener()
    link = make(tmp_path, graph=graph, sync=sync, clock=clock, logs=logs, opener=opener)
    assert link.step() == 'waiting' and graph.asked == []             # nobody publishes /robot_description yet
    rsp(graph, True)
    assert link.step() == 'settling'
    assert graph.asked == [('robot_state_publisher', '/')] and sync.hurried == 1
    assert any('robot_state_publisher runs on sim time' in m for m in logs)
    clock.t += sim_link.SETTLE_S
    assert link.step() == 'waiting_link' and opener.urls == []        # the link comes with the sync's answer
    sync.answer('same', {'status': 'same', 'avatar_id': 'a1', 'world_url': WORLD})
    assert link.step() == 'opened'
    assert opener.urls == [WORLD + '&ros=1']
    assert any(m.startswith('[xparo world] XPARO World: ' + WORLD + '&ros=1') for m in logs)
    state = json.loads((tmp_path / 'state' / 'world_link.json').read_text())
    assert state['run'] == 'boot:4242:777' and state['opened'] is True
    # later answers (reconnects, the hourly check) never open it again in this process
    sync.answer('same', {'world_url': WORLD})
    assert link.step() == 'opened' and opener.urls == [WORLD + '&ros=1']


def test_once_per_launch_across_respawns(tmp_path):
    sync, clock, logs, opener = FakeSync(), Clock(), [], Opener()
    first = make(tmp_path, mode='true', sync=sync, clock=clock, opener=opener)
    assert run_to_link(first, clock, sync) == 'opened'
    # ros2 launch respawned the node (or an OTA update restarted it): same parent, same boot
    sync2, clock2 = FakeSync(), Clock()
    again = make(tmp_path, mode='true', sync=sync2, clock=clock2, opener=opener, logs=logs)
    assert run_to_link(again, clock2, sync2) == 'printed'
    assert opener.urls == [WORLD + '&ros=1']
    assert any('opened earlier in this launch' in m and WORLD in m for m in logs)
    # a new launch opens it again
    sync3, clock3 = FakeSync(), Clock()
    new = make(tmp_path, mode='true', sync=sync3, clock=clock3, opener=opener, run='boot:5000:888')
    assert run_to_link(new, clock3, sync3) == 'opened' and len(opener.urls) == 2


def test_wall_time_does_nothing(tmp_path):
    graph, sync, logs, opener = FakeGraph(), FakeSync(), [], Opener()
    rsp(graph, False)
    link = make(tmp_path, graph=graph, sync=sync, logs=logs, opener=opener)
    assert link.step() == 'wall' and link.done
    sync.answer('applied', {'world_url': WORLD})
    assert link.step() == 'wall'
    assert opener.urls == [] and logs == [] and sync.hurried == 0 and len(graph.asked) == 1


def test_a_node_that_never_answers_counts_as_wall_time_with_one_hint(tmp_path):
    graph, logs = FakeGraph(), []
    rsp(graph, None)
    link = make(tmp_path, graph=graph, sync=FakeSync(), logs=logs)
    assert [link.step() for _ in range(sim_link.UNKNOWN_TRIES)] == ['unknown'] * (sim_link.UNKNOWN_TRIES - 1) + ['wall']
    assert len(logs) == 1 and 'use_sim_time:=true' in logs[0]


def test_rosbridge_is_never_the_robot_state_publisher(tmp_path):
    graph = FakeGraph()
    graph.pubs['/robot_description'] = [('rosbridge_websocket', '/')]
    link = make(tmp_path, graph=graph, sync=FakeSync())
    assert link.step() == 'waiting' and graph.asked == []


def test_xparo_sim_false_does_nothing_at_all(tmp_path):
    graph, sync = FakeGraph(), FakeSync()
    rsp(graph, True)
    link = make(tmp_path, mode='false', graph=graph, sync=sync)
    assert link.step() == 'off' and graph.asked == [] and sync.hurried == 0


def test_explicit_sim_mode_waits_for_the_model_and_hints_once(tmp_path):
    graph, sync, clock, logs = FakeGraph(), FakeSync(), Clock(), []
    link = make(tmp_path, mode='True', graph=graph, sync=sync, clock=clock, logs=logs)
    assert link.step() == 'settling' and sync.hurried == 1 and graph.asked == []
    assert logs == ['[xparo world] Sim mode (use_sim_time:=true): XPARO World is the simulator. Its link comes with '
                    'the robot model\'s sync.']
    clock.t += sim_link.WAIT_HINT_S
    assert link.step() == 'waiting_link'
    clock.t += 600
    assert link.step() == 'waiting_link'
    assert sum('still waiting' in m for m in logs) == 1


def test_an_unknown_mode_word_is_auto_with_a_note(tmp_path):
    logs = []
    link = make(tmp_path, mode='sometimes', graph=FakeGraph(), logs=logs)
    assert link.mode == sim_link.AUTO and len(logs) == 1 and '"sometimes"' in logs[0]


# ------------------------------------------------------------------ no link

@pytest.mark.parametrize('result, body, words', [
    ('applied', {'status': 'applied', 'avatar_id': 'a1', 'version': 2}, 'sent no XPARO World link'),
    ('same', {'status': 'same', 'avatar_id': 'a1'}, 'sent no XPARO World link'),
    ('not_found', None, '404'),
])
def test_no_world_url_says_so_once_and_opens_nothing(tmp_path, result, body, words):
    sync, clock, logs, opener = FakeSync(), Clock(), [], Opener()
    link = make(tmp_path, mode='true', sync=sync, clock=clock, logs=logs, opener=opener)
    assert link.step() == 'settling'
    clock.t += sim_link.SETTLE_S
    sync.answer(result, body)
    assert link.step() == 'no_link' and opener.urls == []
    said = [m for m in logs if 'Nothing was opened' in m]
    assert len(said) == 1 and words in said[0] and 'beta' not in said[0].lower()
    assert link.step() == 'no_link' and len([m for m in logs if 'Nothing was opened' in m]) == 1


def test_robot_model_sync_off_means_no_link(tmp_path):
    clock, logs, opener = Clock(), [], Opener()
    link = make(tmp_path, mode='true', sync=None, clock=clock, logs=logs, opener=opener)
    assert link.step() == 'settling'
    clock.t += sim_link.SETTLE_S
    assert link.step() == 'no_link' and opener.urls == []
    assert 'xparo_urdf' in logs[-1]


def test_a_link_off_the_robots_website_is_never_opened(tmp_path):
    sync, clock, logs, opener = FakeSync(), Clock(), [], Opener()
    link = make(tmp_path, mode='true', sync=sync, clock=clock, logs=logs, opener=opener)
    assert run_to_link(link, clock, sync, {'world_url': 'https://evil.example/world/x'}) == 'bad_link'
    assert opener.urls == [] and 'does not open' in logs[-1]


# ------------------------------------------------------------------ another simulator on /clock

def test_gazebo_ticking_on_clock_is_the_simulator(tmp_path):
    graph, sync, clock, logs, opener = FakeGraph(), FakeSync(), Clock(), [], Opener()
    rsp(graph, True)
    graph.pubs['/clock'] = [('bridge_ros_gz', '/'), ('rosbridge_websocket', '/')]
    graph.ticks = True
    link = make(tmp_path, graph=graph, sync=sync, clock=clock, logs=logs, opener=opener)
    link.step()
    assert run_to_link(link, clock, sync) == 'simulator' and opener.urls == []
    said = logs[-1]
    assert 'bridge_ros_gz publishes /clock' in said and 'Gazebo' in said and 'refuses to connect' in said
    assert 'rosbridge_websocket' not in said


def test_a_silent_gazebo_bridge_is_named_and_the_world_still_opens(tmp_path):
    graph, sync, clock, logs, opener = FakeGraph(), FakeSync(), Clock(), [], Opener()
    rsp(graph, True)
    graph.pubs['/clock'] = [('bridge_ros_gz', '/')]
    link = make(tmp_path, graph=graph, sync=sync, clock=clock, logs=logs, opener=opener)
    link.step()
    assert run_to_link(link, clock, sync) == 'opened' and opener.urls == [WORLD + '&ros=1']
    said = [m for m in logs if 'bridge_ros_gz advertises /clock but sends nothing' in m]
    # not an error: the World ignores a silent bridge and supplies /clock itself (WW1b)
    assert len(said) == 1 and 'use_simulator:=False' in said[0] and 'That is fine' in said[0]
    assert 'refuses' not in said[0] and 'supplies /clock' in said[0]


def test_the_worlds_own_rosbridge_clock_is_not_another_simulator(tmp_path):
    graph, sync, clock, opener = FakeGraph(), FakeSync(), Clock(), Opener()
    rsp(graph, True)
    graph.pubs['/clock'] = [('rosbridge_websocket', '/')]
    graph.ticks = True
    link = make(tmp_path, graph=graph, sync=sync, clock=clock, opener=opener)
    link.step()
    assert run_to_link(link, clock, sync) == 'opened'


# ------------------------------------------------------------------ printing instead of opening

@pytest.mark.parametrize('open_browser, reason, words', [
    ('false', None, 'xparo_open_browser is false'),
    ('auto', 'this is an SSH session', 'ssh -L 9090:localhost:9090'),
    ('auto', 'no desktop here (DISPLAY and WAYLAND_DISPLAY are not set)', 'no desktop'),
    ('auto', 'xparo runs as root', 'root'),
])
def test_without_a_desktop_the_link_is_printed(tmp_path, open_browser, reason, words):
    sync, clock, logs, opener = FakeSync(), Clock(), [], Opener()
    link = make(tmp_path, mode='true', sync=sync, clock=clock, logs=logs, opener=opener, open_browser=open_browser,
                desktop=lambda: reason, task='Patrol 1')
    assert run_to_link(link, clock, sync) == 'printed' and opener.urls == []
    assert logs[-2] == f'[xparo world] XPARO World: {WORLD}&ros=1&task=Patrol%201'
    assert words in logs[-1]
    assert not (tmp_path / 'state' / 'world_link.json').exists()   # a later desktop launch still opens it


def test_a_browser_that_cannot_start_is_printed(tmp_path):
    sync, clock, logs = FakeSync(), Clock(), []
    for opener in (Opener(OSError('gone')), Opener(False)):
        link = make(tmp_path, mode='true', sync=sync, clock=clock, logs=logs, opener=opener)
        assert run_to_link(link, clock, sync) == 'printed'
    assert any('could not be started (OSError)' in m for m in logs) and any('no xdg-open' in m for m in logs)


# ------------------------------------------------------------------ the engine and the thread

def test_the_thread_runs_to_the_end(tmp_path):
    sync, opener = FakeSync(), Opener()
    link = make(tmp_path, mode='true', sync=sync, clock=time.monotonic, opener=opener)
    sync.answer('applied', {'world_url': WORLD})
    old = sim_link.SETTLE_S
    try:
        sim_link.SETTLE_S = 0.0
        link.start()
        deadline = time.monotonic() + 10
        while not link.done and time.monotonic() < deadline:
            time.sleep(0.05)
    finally:
        sim_link.SETTLE_S = old
        link.stop()
    assert link.result == 'opened' and opener.urls == [WORLD + '&ros=1']


def _engine(tmp_path):
    from xparo.engine import Engine
    engine = Engine('secret', 'proj-sim-test', connection_type='offline')
    engine.tmp_folder = str(tmp_path)
    return engine


def test_engine_setup(tmp_path):
    engine = _engine(tmp_path)
    assert engine.setup_sim_link('false') is None and engine.sim_link is None
    assert engine.setup_sim_link('auto') is None                   # auto needs the ROS graph
    sync = engine.setup_urdf_sync('auto')
    try:
        link = engine.setup_sim_link('true', 'false', 'Patrol', topic='/r1/robot_description')
        try:
            assert link is engine.sim_link and link.mode == sim_link.TRUE and link.open_mode == sim_link.FALSE
            assert link.task == 'Patrol' and link.topic == '/r1/robot_description' and link.sync is sync
            assert link.on_sync_answer in sync._listeners
            assert link.state_path == os.path.join(str(tmp_path), 'xparo', 'proj-sim-test', 'world_link.json')
            assert link._thread is not None and link._thread.daemon
        finally:
            link.stop()
        engine.transport = type('TetheredTcpTransport', (), {})()
        assert engine.setup_sim_link('true') is None
    finally:
        sync.stop()


# ------------------------------------------------------------------ the ROS side, for real

rclpy_needed = pytest.mark.skipif(not __import__('importlib').util.find_spec('rclpy'), reason='needs rclpy (ROS 2)')


@pytest.fixture
def ros(monkeypatch):
    """An rclpy context on a domain of its own, with an executor spinning in a thread (as xparo_ros spins)."""
    rclpy = pytest.importorskip('rclpy')
    from rclpy.executors import MultiThreadedExecutor
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.setenv('ROS_DOMAIN_ID', '179')
    context = rclpy.Context()
    rclpy.init(context=context)
    executor = MultiThreadedExecutor(context=context)
    nodes = []

    def node(name, **kwargs):
        made = rclpy.create_node(name, context=context, **kwargs)
        nodes.append(made)
        executor.add_node(made)
        return made
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    yield node
    executor.shutdown()
    for made in nodes:
        made.destroy_node()
    rclpy.shutdown(context=context)


def _until(check, seconds=10):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        value = check()
        if value:
            return value
        time.sleep(0.1)
    return check()


@rclpy_needed
def test_ros_graph_reads_robot_state_publishers_use_sim_time(ros):
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    on_sim = ros('robot_state_publisher', parameter_overrides=[Parameter('use_sim_time', value=True)])
    on_wall = ros('wall_state_publisher', namespace='/r2')
    for publisher in (on_sim, on_wall):
        publisher.create_publisher(String, 'robot_description', latched).publish(String(data='<robot name="r"/>'))
    xparo = ros('xparo')
    graph = sim_link.RosGraph(xparo)
    assert _until(lambda: ('robot_state_publisher', '/') in graph.publishers('/robot_description'))
    assert _until(lambda: ('wall_state_publisher', '/r2') in graph.publishers('/r2/robot_description'))
    assert graph.use_sim_time('robot_state_publisher', '/') is True
    assert graph.use_sim_time('wall_state_publisher', '/r2') is False
    started = time.monotonic()
    assert graph.use_sim_time('nobody_here', '/', timeout=0.5) is None
    assert time.monotonic() - started < 3
    # the whole decision, through the real graph
    link = SimLink('auto', 'auto', '', '/nonexistent', graph=graph, opener=Opener(), desktop=lambda: None)
    assert link.step() == 'settling' and link.sim is True


@rclpy_needed
def test_ros_graph_hears_clock_ticks(ros):
    from rosgraph_msgs.msg import Clock as ClockMsg
    xparo = ros('xparo')
    graph = sim_link.RosGraph(xparo)
    assert graph.clock_ticks(0.5) is False
    gazebo = ros('bridge_ros_gz')
    publisher = gazebo.create_publisher(ClockMsg, '/clock', 10)
    gazebo.create_timer(0.05, lambda: publisher.publish(ClockMsg()))
    assert _until(lambda: ('bridge_ros_gz', '/') in graph.publishers('/clock'))
    assert graph.clock_ticks(3.0) is True
    assert all(s.topic_name != '/clock' for s in xparo.subscriptions)      # the listener is gone again


@rclpy_needed
def test_keep_wall_time(ros):
    from rclpy.parameter import Parameter
    logs = []
    leaked = ros('xparo_on_sim', parameter_overrides=[Parameter('use_sim_time', value=True)])
    assert leaked.get_clock().ros_time_is_active
    assert sim_link.keep_wall_time(leaked, logs.append) is True
    assert leaked.get_parameter('use_sim_time').value is False
    assert not leaked.get_clock().ros_time_is_active
    assert len(logs) == 1 and 'stays on wall time' in logs[0]
    plain = ros('xparo_on_wall')
    assert sim_link.keep_wall_time(plain, logs.append) is False and len(logs) == 1
