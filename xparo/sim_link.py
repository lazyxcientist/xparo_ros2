"""XPARO World as the simulator: in sim mode the robot opens its project's World page once per launch.

Parameters (xparo_ros.py; launch/xparo_launch.py passes its `use_sim_time:=` as xparo_sim -- never as the xparo
node's own use_sim_time: the node stays on wall time, its timers would stop without /clock):
    xparo_sim           auto (default): sim mode when the node publishing /robot_description (robot_state_publisher;
                        or xparo_robot_description_topic) runs with use_sim_time:=true, read through its parameter
                        service (3 s timeout; a node that never answers counts as wall time, with one hint line).
                        true: sim mode. false: nothing below happens at all.
                        A use_sim_time:=true that reached the xparo node itself (a parent launch's SetParameter) is
                        taken as true, and the node is put back on wall time (keep_wall_time).
    xparo_open_browser  auto (default): open the link in a browser when this machine has a desktop; false: print it.
    xparo_task          optional: the task the World page preselects (&task=<xparo_task>).
    xparo_make_it_offline  (the launch's make_it_offline:=) true: the link also asks for &offline=1 -- the World page
                        is then never in Live (it opens Private, the project room) and downloads the map around the
                        robot's spawn into the browser on its first load; later loads use the kept map. Default false. The heartbeat
                        tells the website too ("make_it_offline"), so the project's "Enter sim world" does the same.

In sim mode:
 1. the robot model is offered at once, without the 0-60 s connect jitter (urdf_sync.UrdfSync.hurry).
 2. the website's answers to it (offer `upload` / `same` / `paused`, commit `applied`) carry `world_url`, the absolute
    "<site>/world/<project slug>?avatar=<model id>" when the project has XPARO World. The robot prints
    world_url + "&ros=1" (+ "&task=<xparo_task>") -- ros=1: the page connects its ROS 2 bridge after Start -- and
    opens it once per launch. No world_url in the answer, a 404 (the project takes no robot models), or the robot
    model sync off (xparo_urdf): one line saying so, and nothing is opened.
 3. right before that, another node publishing /clock (rosbridge, which the World publishes through, is not another):
    - /clock ticks: Gazebo (or another simulator, or a bag player) is the simulator. One message says so and how to
      relaunch; nothing is opened (XPARO World's ROS 2 bridge refuses to connect while another simulator runs).
    - advertised but silent (Nav2's tb3/tb4_simulation_launch.py start their Gazebo bridge even with
      use_simulator:=False; it never publishes without Gazebo): fine -- XPARO World ignores it and supplies /clock once
      its page connects. One line says so; the link is printed and opened as usual.

Once per launch: a launch is this process's parent (ros2 launch or ros2 run; a respawn and an OTA restart keep it) on
this boot -- the boot id, the parent's pid and its start time, kept in <tmp>/xparo/<project>/world_link.json once
the link was opened. A respawned node prints the link again without opening a second tab.

Opening, only with a desktop: never over SSH (SSH_CONNECTION / SSH_CLIENT / SSH_TTY), as root, in a container
(Docker / Podman), in WSL, or without DISPLAY / WAYLAND_DISPLAY (Linux) -- then the link is only printed (it always
is). xdg-open (Linux) or open (macOS), detached in a session of its own, its output thrown away; on Linux never
Python's webbrowser (with no desktop browser it runs a console one in the foreground). The link opens only when it is
http(s) on the robot's own website (the host of website_base_url, give or take www.).
"""
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.parse

AUTO, TRUE, FALSE = 'auto', 'true', 'false'
TRUE_WORDS = frozenset({'true', '1', 'yes', 'on'})
FALSE_WORDS = frozenset({'false', '0', 'no', 'off', 'none'})
STATE_FILE = 'world_link.json'
TOPIC = '/robot_description'
CLOCK = '/clock'
PARAM_TIMEOUT_S = 3.0      # robot_state_publisher's get_parameters
UNKNOWN_TRIES = 3          # ... not answering this many times: wall time
POLL_S = 2.0
SLOW_POLL_S = 5.0          # after a minute with nobody publishing /robot_description
SETTLE_S = 5.0             # sim mode known this long before the /clock check (a Gazebo bridge starting late)
CLOCK_LISTEN_S = 2.0       # listening for /clock ticks from another publisher
WAIT_HINT_S = 90.0         # sim mode and no link yet after this long: one hint line
MAX_URL = 2000
MAX_TASK = 200
LOG_PREFIX = '[xparo world]'


def _text(value):
    return str(value if value is not None else '').strip()


def parse_sim_mode(value):
    """xparo_sim / the launch's use_sim_time -> AUTO, TRUE or FALSE (None for a word it does not know)."""
    text = _text(value).lower()
    if text in ('', AUTO):
        return AUTO
    if text in TRUE_WORDS:
        return TRUE
    if text in FALSE_WORDS:
        return FALSE
    return None


def parse_open_browser(value):
    return FALSE if _text(value).lower() in FALSE_WORDS else AUTO


def parse_offline(value):
    """xparo_make_it_offline / the launch's make_it_offline -> True only for true / 1 / yes / on."""
    return _text(value).lower() in TRUE_WORDS


def is_rosbridge(node_name):
    """rosbridge_websocket (and friends): the XPARO World page publishes through it, so it is never 'another'."""
    return str(node_name or '').startswith('rosbridge')


def _read(path):
    try:
        with open(path, 'r') as file:
            return file.read()
    except OSError:
        return ''


def run_key(proc='/proc', getppid=os.getppid):
    """This launch: '<boot id>:<parent pid>:<parent start time>' (ros2 launch / ros2 run is the parent; a respawned
    or OTA-restarted node has the same one). '-' for a part this system does not show."""
    ppid = getppid()
    boot = _read(f'{proc}/sys/kernel/random/boot_id').strip() or '-'
    stat = _read(f'{proc}/{ppid}/stat')
    try:
        start = stat.rsplit(')', 1)[1].split()[19]      # field 22 (starttime), after "pid (comm)"
    except IndexError:
        start = '-'
    return f'{boot}:{ppid}:{start}'


def no_desktop_reason(env=None, euid=None, exists=os.path.exists, read=_read, platform=None):
    """None when a browser may be opened here, else why not (in words)."""
    env = os.environ if env is None else env
    platform = sys.platform if platform is None else platform
    if env.get('SSH_CONNECTION') or env.get('SSH_CLIENT') or env.get('SSH_TTY'):
        return 'this is an SSH session'
    if euid is None:
        euid = os.geteuid() if hasattr(os, 'geteuid') else -1
    if euid == 0:
        return 'xparo runs as root'
    if exists('/.dockerenv') or exists('/run/.containerenv') or env.get('container'):
        return 'xparo runs in a container'
    if env.get('WSL_DISTRO_NAME') or env.get('WSL_INTEROP') or 'microsoft' in read('/proc/sys/kernel/osrelease').lower():
        return 'this is WSL'
    if platform.startswith('linux') and not (env.get('DISPLAY') or env.get('WAYLAND_DISPLAY')):
        return 'no desktop here (DISPLAY and WAYLAND_DISPLAY are not set)'
    return None


def open_url(url, which=None, popen=None, platform=None, browser_open=None):
    """Opens url in the desktop's browser without waiting for it; False when there is no way to."""
    which = which or shutil.which
    popen = popen or subprocess.Popen
    platform = sys.platform if platform is None else platform
    exe = which('xdg-open') if platform.startswith('linux') else which('open') if platform == 'darwin' else None
    if exe:
        process = popen([exe, url], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                        start_new_session=True, close_fds=True)
        threading.Thread(target=process.wait, name='xparo-world-open', daemon=True).start()   # no zombie left
        return True
    if platform.startswith('linux'):
        return False
    if browser_open is None:
        import webbrowser
        browser_open = webbrowser.open
    threading.Thread(target=browser_open, args=(url,), name='xparo-world-open', daemon=True).start()
    return True


LOOPBACK = frozenset({'localhost', '127.0.0.1', '::1'})


def _same_site(host):
    """A host name as compared with the robot's website: www.example.com is example.com, localhost is 127.0.0.1."""
    host = (host or '').lower()
    if host in LOOPBACK:
        return '127.0.0.1'
    return host[4:] if host.startswith('www.') else host


def world_link(world_url, task='', base_url=None, offline=False):
    """world_url + '&ros=1' (+ '&task=...') (+ '&offline=1' with make_it_offline), or None when world_url is not an
    http(s) link on the robot's own website (its host, give or take a www. prefix)."""
    url, base = _text(world_url), _text(base_url)
    if url.startswith('/') and not url.startswith('//') and base:
        url = base.rstrip('/') + url              # a website answering with a path: on its own host
    if not url or len(url) > MAX_URL or any(ch.isspace() or ord(ch) < 32 or ord(ch) == 127 for ch in url):
        return None
    parts = urllib.parse.urlsplit(url)
    if parts.scheme not in ('http', 'https') or not parts.hostname:
        return None
    if base and _same_site(urllib.parse.urlsplit(base).hostname) != _same_site(parts.hostname):
        return None
    url, hash_mark, fragment = url.partition('#')
    url += ('&' if '?' in url else '?') + 'ros=1'
    task = _text(task)[:MAX_TASK]
    if task:
        url += '&task=' + urllib.parse.quote(task, safe='')
    if offline:
        url += '&offline=1'
    return url + hash_mark + fragment


def keep_wall_time(node, log=print):
    """True when use_sim_time:=true reached the xparo node itself (a parent launch's SetParameter): the node is put
    back on wall time -- its timers (diagnostics, health, rosbag control) would stop without /clock -- and the caller
    takes it as sim mode."""
    try:
        value = node.get_parameter('use_sim_time').value
    except Exception:
        return False
    if value is not True:
        return False
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    try:
        log(f'{LOG_PREFIX} use_sim_time:=true reached the xparo node itself (a parent launch\'s SetParameter?): taken '
            'as sim mode. The xparo node stays on wall time (its timers would stop without /clock).')
    except Exception:
        pass
    return True


class RosGraph:
    """What SimLink asks the ROS graph, through the xparo node (called from SimLink's own thread while the node
    spins in the main thread)."""

    def __init__(self, node):
        self.node = node
        self._clients = {}

    def publishers(self, topic):
        """[(node name, namespace)] of the publishers of topic, the xparo node left out."""
        try:
            infos = self.node.get_publishers_info_by_topic(topic)
            own = (self.node.get_name(), self.node.get_namespace())
        except Exception:
            return []
        return [(i.node_name, i.node_namespace) for i in infos if (i.node_name, i.node_namespace) != own]

    def use_sim_time(self, name, namespace, timeout=PARAM_TIMEOUT_S):
        """That node's use_sim_time (True / False), or None when it does not answer in time."""
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters
        service = f'{(namespace or "").rstrip("/")}/{name}/get_parameters'
        client = self._clients.get(service)
        if client is None:
            client = self._clients[service] = self.node.create_client(GetParameters, service)
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        request = GetParameters.Request()
        request.names = ['use_sim_time']
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        if not future.done():
            remove = getattr(client, 'remove_pending_request', None)
            if remove is not None:
                remove(future)
            return None
        values = list(getattr(future.result(), 'values', None) or [])
        if not values or values[0].type != ParameterType.PARAMETER_BOOL:
            return None
        return bool(values[0].bool_value)

    def clock_ticks(self, seconds=CLOCK_LISTEN_S):
        """True when a /clock message arrives within `seconds`."""
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock
        heard = threading.Event()
        subscription = self.node.create_subscription(
            Clock, CLOCK, lambda _msg: heard.set(), QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        try:
            return heard.wait(seconds)
        finally:
            try:
                self.node.destroy_subscription(subscription)
            except Exception:
                pass


class SimLink:
    """Sim mode and the XPARO World link (see the module docstring). Thread-free core for tests: step();
    start() runs it in a daemon thread until it is done."""

    def __init__(self, mode, open_browser, task, state_dir, graph=None, sync=None, base_url=None, topic=None,
                 log=print, clock=time.monotonic, opener=None, desktop=None, run_id=None, on_decided=None,
                 offline=False):
        self.mode = parse_sim_mode(mode)
        self.open_mode = parse_open_browser(open_browser)
        self.task = _text(task)[:MAX_TASK]
        self.offline = parse_offline(offline)      # make_it_offline: the link asks for &offline=1
        self.state_dir = state_dir
        self.graph, self.sync, self.base_url = graph, sync, base_url
        self.topic = _text(topic) or TOPIC
        self._log, self.clock = log, clock
        self.opener = opener or open_url
        self.desktop = desktop or no_desktop_reason
        self.run_id = run_id or run_key
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._thread = None
        self._stopped = False
        self._started_at = None
        self._tries = 0
        self._hinted = False
        self.sim = None            # None: not known yet; True / False
        # (ST1, F8) called once with True / False when sim mode is decided (the engine tells the website at once)
        self.on_decided = on_decided
        self.sim_since = None
        self.url = None            # the website's world_url
        self.no_link = None        # why no link came: 'not_found', 'no_url'
        self.done = False
        self.result = None
        if self.mode is None:
            self.log(f'xparo_sim / use_sim_time "{_text(mode)[:40]}" is not auto, true or false: auto is used.')
            self.mode = AUTO
        if sync is not None:
            sync.add_listener(self.on_sync_answer)

    def log(self, message):
        try:
            self._log(f'{LOG_PREFIX} {message}')
        except Exception:
            pass

    # ---------------- the robot model sync's answers
    def on_sync_answer(self, result, body):
        url = body.get('world_url') if isinstance(body, dict) else None
        with self._lock:
            if isinstance(url, str) and url.strip():
                self.url, self.no_link = url.strip(), None
            elif self.url is None:
                if result == 'not_found':
                    self.no_link = 'not_found'
                elif result in ('same', 'applied', 'paused'):
                    self.no_link = 'no_url'
        self._wake.set()

    # ---------------- the loop
    def step(self):
        """One decision; returns what happened."""
        if self.done:
            return self.result
        now = self.clock()
        if self._started_at is None:
            self._started_at = now
        if self.sim is None:
            decided = self._decide(now)
            if self.sim is None:
                return decided
            self._tell_decided()
            if self.sim is False:
                return self._finish('off' if self.mode == FALSE else 'wall')
        if now - self.sim_since < SETTLE_S:
            return 'settling'
        with self._lock:
            url, no_link = self.url, self.no_link
        if url is None and no_link is None and self.sync is not None:
            if not self._hinted and now - self.sim_since >= WAIT_HINT_S:
                self._hinted = True
                self.log(f'Sim mode: still waiting for the robot model to sync (nothing on {self.topic} yet, this '
                         'robot not signed in, or the website not answering). Its answer brings the XPARO World link.')
            return 'waiting_link'
        if url is None:
            self.log(self._no_link_text(no_link))
            return self._finish('no_link')
        link = world_link(url, self.task, self.base_url() if callable(self.base_url) else self.base_url,
                          offline=self.offline)
        if link is None:
            self.log('Sim mode: the website sent an XPARO World link this robot does not open (not an http(s) '
                     'link on its own website); open the World from the dashboard.')
            return self._finish('bad_link')
        if self._other_simulator():
            return self._finish('simulator')
        return self._finish(self._show(link))

    def _tell_decided(self):
        if self.on_decided is None:
            return
        try:
            self.on_decided(self.sim)
        except Exception as exc:  # noqa: BLE001 -- telling the website is best effort; the heartbeat carries it too
            self.log(f'Sim mode: could not tell the website at once ({type(exc).__name__}).')

    def _finish(self, result):
        self.done, self.result = True, result
        return result

    def _decide(self, now):
        if self.mode == FALSE:
            self.sim = False
            return 'off'
        if self.mode == TRUE:
            self._sim_on(now, 'Sim mode (use_sim_time:=true): XPARO World is the simulator.')
            return 'sim'
        if self.graph is None:
            self.sim = False
            return 'wall'
        publishers = [p for p in self.graph.publishers(self.topic) if not is_rosbridge(p[0])]
        if not publishers:
            return 'waiting'
        answers = [(name, ns, self.graph.use_sim_time(name, ns)) for name, ns in publishers[:3]]
        on = [name for name, _ns, value in answers if value is True]
        if on:
            self._sim_on(now, f'Sim mode: {on[0]} runs on sim time (use_sim_time:=true), so XPARO World is the '
                              'simulator.')
            return 'sim'
        if any(value is False for _n, _ns, value in answers):
            self.sim = False
            return 'wall'
        self._tries += 1
        if self._tries < UNKNOWN_TRIES:
            return 'unknown'
        self.sim = False
        self.log(f'{publishers[0][0]} did not say whether it runs on sim time. To test in XPARO World, launch xparo '
                 'with use_sim_time:=true.')
        return 'wall'

    def _sim_on(self, now, message):
        self.sim, self.sim_since = True, now
        if self.sync is None:
            self.log(message)
            return
        self.log(message + ' Its link comes with the robot model\'s sync.')
        self.sync.hurry()

    def _no_link_text(self, why):
        if self.sync is None:
            return ('Sim mode, but the robot model sync is off (xparo_urdf), so the website sends no XPARO World '
                    'link. Nothing was opened; open the World from the dashboard.')
        if why == 'not_found':
            return ('Sim mode, but this project does not take robot models (the website answered 404), so there is '
                    'no XPARO World link. Nothing was opened.')
        return ('Sim mode, but the website sent no XPARO World link for this project (XPARO World is not on for '
                'it, or the website is older). Nothing was opened.')

    def _other_simulator(self):
        """True when another simulator drives /clock (then nothing is opened); logs what it found."""
        if self.graph is None:
            return False
        names = sorted({name for name, _ns in self.graph.publishers(CLOCK) if not is_rosbridge(name)})
        if not names:
            return False
        who = ', '.join(names[:3])
        if self.graph.clock_ticks():
            self.log(f'{who} publishes /clock: Gazebo (or another simulator, or a bag player) is your simulator, so '
                     'XPARO World is not opened -- its ROS 2 bridge refuses to connect while another simulator runs. '
                     'To make XPARO World the simulator, launch your robot without Gazebo (README: Test in XPARO '
                     'World).')
            return True
        self.log(f'{who} advertises /clock but sends nothing: Gazebo\'s bridge, which Nav2\'s tb3/tb4_simulation_launch.py '
                 'start even with use_simulator:=False. That is fine: XPARO World ignores it and supplies /clock once '
                 'its page connects.')
        return False

    def _show(self, link):
        key = self.run_id()
        state = self._load_state()
        if state.get('run') == key and state.get('opened'):
            self.log(f'XPARO World: {link} (opened earlier in this launch)')
            return 'printed'
        reason = 'xparo_open_browser is false' if self.open_mode == FALSE else self.desktop()
        if reason is None:
            try:
                opened = self.opener(link)
            except Exception as exc:
                opened, reason = False, f'the browser could not be started ({type(exc).__name__})'
            if opened:
                self._save_state(run=key, opened=True, url=link, at=time.time())
                self.log(f'XPARO World: {link} (opened in your browser; press Start there)')
                return 'opened'
            reason = reason or 'no xdg-open here'
        self.log(f'XPARO World: {link}')
        hint = (' The World page connects to rosbridge on localhost:9090, so open it on the machine rosbridge runs on, '
                'or forward the port first (ssh -L 9090:localhost:9090 <this machine>).')
        self.log(f'Open it in a browser (not opened here: {reason}).' + (hint if 'SSH' in reason else ''))
        return 'printed'

    # ---------------- state (once per launch)
    @property
    def state_path(self):
        return os.path.join(self.state_dir, STATE_FILE)

    def _load_state(self):
        try:
            with open(self.state_path, 'r') as file:
                state = json.load(file)
            return state if isinstance(state, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save_state(self, **fields):
        try:
            os.makedirs(self.state_dir, exist_ok=True)
            tmp = self.state_path + '.tmp'
            with open(tmp, 'w') as file:
                json.dump(fields, file)
            os.replace(tmp, self.state_path)
        except OSError:
            pass

    # ---------------- the thread
    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._loop, name='xparo-sim-link', daemon=True)
            self._thread.start()
        return self

    def stop(self):
        self._stopped = True
        self._wake.set()

    def _loop(self):
        while not self._stopped and not self.done:
            try:
                self.step()
            except Exception as exc:          # never take the xparo node down
                self.log(f'Sim mode check stopped ({type(exc).__name__}).')
                self._finish('error')
                return
            slow = self.sim is None and self._started_at is not None and self.clock() - self._started_at > 60
            self._wake.wait(SLOW_POLL_S if slow else POLL_S)
            self._wake.clear()
