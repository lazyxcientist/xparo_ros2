"""Every ROS 2 version, and no ROS at all (XA1 matrix, 2026-12-12).

Found by building and running the package in the official ros:<distro>-ros-base images and python:3.x-slim:
- With no ROS 2 installed, `import xparo.engine` failed (engine -> database -> blackbox_manager ->
  rosbag_control imported rclpy / std_msgs / rosbag2_interfaces at module level, only for constants), so the
  "Engine is plain Python" use in TESTING.md and a pip install could not work.
- On ROS 2 Foxy, Humble and Kilted the node did not start at all: their rosbag2_interfaces has no recorder
  Record service (Jazzy, Lyrical and Rolling have it), so
  `from xparo.rosbag_control import RosbagControl` raised ImportError in xparo_ros.py and the launch file.
Each case is simulated here by hiding modules in a child interpreter, so it is checked on any machine.
"""
import ast
import os
import shutil
import subprocess
import sys
import textwrap
import types

import pytest

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROS_MODULES = ("rclpy", "rcl_interfaces", "std_msgs", "sensor_msgs", "diagnostic_msgs", "rosbag2_interfaces",
               "ament_index_python", "launch", "launch_ros", "nav2_msgs", "xacro", "builtin_interfaces",
               "rosidl_runtime_py", "rpyutils")

_HIDE = """
import sys
class _Hide:
    names = set(sys.argv[1].split(','))
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in self.names:
            raise ModuleNotFoundError('hidden by the test: ' + name, name=name)
        return None
sys.meta_path.insert(0, _Hide())
for _m in list(sys.modules):
    if _m.split('.')[0] in _Hide.names:
        del sys.modules[_m]
"""


def run_hiding(hidden, code):
    """Runs `code` in a fresh interpreter (this package first on sys.path) where `hidden` cannot be imported."""
    env = dict(os.environ, PYTHONPATH=os.pathsep.join([PACKAGE] + [p for p in os.environ.get("PYTHONPATH", "").split(os.pathsep) if p]))
    return subprocess.run([sys.executable, "-c", _HIDE + textwrap.dedent(code), ",".join(hidden)],
                          cwd=PACKAGE, env=env, capture_output=True, text=True, timeout=180)


def test_the_core_imports_and_runs_a_tree_without_ros(tmp_path):
    result = run_hiding(ROS_MODULES, """
        import xparo.engine, xparo.standalone, xparo.rosbag_control as rc
        from xparo.blackbox_manager import BlackboxOrchestrator
        from xparo.bt_engine.executor import BehaviorTreeExecutor
        assert rc.RECORDER_SERVICES_AVAILABLE is False
        assert rc.load_rosbag_config('/nonexistent')['start_mode'] == 'auto'
        e = xparo.engine.Engine('secret', 'proj-no-ros-test', connection_type='offline')
        status, bb = BehaviorTreeExecutor(None, e).run(
            '<Sequence><Script code="n := 2"/><AlwaysSuccess/></Sequence>', {})
        print('STATUS', status, bb.get('n'))
    """)
    assert result.returncode == 0, result.stderr[-2000:]
    assert "STATUS Status.SUCCESS 2" in result.stdout


def test_the_standalone_command_starts_without_ros():
    result = run_hiding(ROS_MODULES, """
        import sys
        from xparo import standalone
        sys.argv = ['xparo-robot', '--help']
        standalone.main()
    """)
    assert result.returncode == 0, result.stderr[-2000:]
    assert "--project-id" in result.stdout and "--secret-key" in result.stdout


def test_the_standalone_robot_resends_unconfirmed_task_history(monkeypatch):
    """Without ROS 2 nothing called Engine.flush_health (the ROS node's 2 s timer does): task-history records the
    server hadn't confirmed were never sent again. One failing round must not stop the next ones."""
    from unittest.mock import MagicMock
    import xparo.bt_engine.executor as executor
    import xparo.engine as engine_module
    import xparo.standalone as standalone

    engine = MagicMock()
    rounds = []

    def flush_health():
        rounds.append(1)
        if len(rounds) == 1:
            raise RuntimeError("first round fails")
    engine.flush_health = flush_health
    monkeypatch.setattr(engine_module, "Engine", lambda *a, **k: engine)
    monkeypatch.setattr(executor, "BehaviorTreeExecutor", lambda *a, **k: MagicMock())
    monkeypatch.setattr(standalone.signal, "signal", lambda *a: None)
    waits = []

    class Event:
        def set(self):
            pass

        def wait(self, timeout):
            waits.append(timeout)
            return len(waits) > 3      # three rounds, then stop
    monkeypatch.setattr(standalone.threading, "Event", Event)

    assert standalone.main(["--project-id", "p", "--secret-key", "k"]) == 0
    assert len(rounds) == 3 and set(waits) == {standalone.HEALTH_PERIOD_SEC} and standalone.HEALTH_PERIOD_SEC <= 2.0


def test_recording_control_is_off_without_the_recorder_services():
    pytest.importorskip("rclpy")
    result = run_hiding(("rosbag2_interfaces",), """
        import os
        os.environ['ROS_DISTRO'] = 'foxy'      # Foxy never had rosbag2_interfaces
        from unittest.mock import MagicMock
        import xparo.rosbag_control as rc
        assert rc.RECORDER_SERVICES_AVAILABLE is False
        try:
            rc.RosbagControl(MagicMock(), '/tmp/xa1-bags')
        except RuntimeError as e:
            print('REFUSED', e)
    """)
    assert result.returncode == 0, result.stderr[-2000:]
    assert "REFUSED" in result.stdout and "no Record service" in result.stdout and "Jazzy" in result.stdout


def test_without_rosbag2_installed_the_warning_says_what_to_install():
    """A ros-core install has no rosbag2 at all: the warning used to blame the ROS version ("Jazzy ... have it")."""
    pytest.importorskip("rclpy")
    result = run_hiding(("rosbag2_interfaces",), """
        import os
        os.environ['ROS_DISTRO'] = 'jazzy'
        import xparo.rosbag_control as rc
        print('MSG', rc.RECORDER_SERVICES_MISSING)
    """)
    assert result.returncode == 0, result.stderr[-2000:]
    assert "rosbag2 is not installed" in result.stdout and "sudo apt install ros-jazzy-rosbag2" in result.stdout


def test_the_node_starts_without_the_recorder_services(tmp_path):
    """Foxy / Humble / Kilted: the whole node comes up (offline, no ads), with no RosbagControl."""
    pytest.importorskip("rclpy")
    result = run_hiding(("rosbag2_interfaces",), """
        import sys
        from unittest.mock import patch
        import rclpy
        with patch('ament_index_python.packages.get_package_share_directory', return_value=%r):
            from xparo import xparo_ros
        rclpy.init(args=['--ros-args', '-p', 'xparo_connection_type:=offline', '-p', "xparo_ads_display:='off'",
                         '-p', 'xparo_project_id:=proj-humble-test'])
        node = xparo_ros.Xparo()
        print('ROSBAG_CONTROL', node.rosbag_control)
        node.destroy_node()
        rclpy.shutdown()
    """ % str(tmp_path))
    shutil.rmtree(os.path.join(PACKAGE, "xparo", "proj-humble-test"), ignore_errors=True)  # the node's ads store
    assert result.returncode == 0, result.stderr[-3000:]
    assert "ROSBAG_CONTROL None" in result.stdout


def test_the_launch_file_loads_without_the_recorder_services():
    pytest.importorskip("launch_ros")  # not "launch": the package's own launch/ folder imports as that name
    result = run_hiding(("rosbag2_interfaces",), """
        import importlib.util
        spec = importlib.util.spec_from_file_location('xparo_launch', 'launch/xparo_launch.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        print('LOADED', hasattr(module, 'generate_launch_description'))
    """)
    assert result.returncode == 0, result.stderr[-2000:]
    assert "LOADED True" in result.stdout


def test_ads_off_reaches_the_node_as_text(tmp_path):
    """`xparo_ads_display:=off` (a value the launch file offers) was YAML-parsed to the bool False by launch_ros,
    and the node crash-looped on InvalidParameterTypeException ('native' is a string parameter), on every distro."""
    pytest.importorskip("launch_ros")
    result = run_hiding((), """
        import importlib.util
        from unittest.mock import patch
        from launch import LaunchContext
        from launch_ros.actions import Node
        from launch_ros.utilities import evaluate_parameters
        with patch('ament_index_python.packages.get_package_share_directory', return_value=%r):
            spec = importlib.util.spec_from_file_location('xparo_launch', 'launch/xparo_launch.py')
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            description = module.generate_launch_description()
        node = [a for a in description.entities if isinstance(a, Node)][0]
        context = LaunchContext()
        context.launch_configurations['xparo_ads_display'] = 'off'
        params = [p for p in evaluate_parameters(context, node._Node__parameters) if isinstance(p, dict)][0]
        print('ADS', repr(params['xparo_ads_display']))
    """ % str(tmp_path))
    assert result.returncode == 0, result.stderr[-2000:]
    assert "ADS 'off'" in result.stdout


def test_the_secret_key_can_come_from_the_environment(tmp_path):
    """The README's `read -rsp ... XPARO_SECRET_KEY; export XPARO_SECRET_KEY` keeps the key off the command line
    (`ps`, shell history); `xparo_secret_key:=` given on the command line still wins."""
    pytest.importorskip("launch_ros")
    result = run_hiding((), """
        import importlib.util, os
        from unittest.mock import patch
        from launch import LaunchContext
        from launch_ros.actions import Node
        from launch_ros.utilities import evaluate_parameters
        with patch('ament_index_python.packages.get_package_share_directory', return_value=%r):
            spec = importlib.util.spec_from_file_location('xparo_launch', 'launch/xparo_launch.py')
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            description = module.generate_launch_description()
        node = [a for a in description.entities if isinstance(a, Node)][0]
        def key(argument=None):
            context = LaunchContext()
            if argument is not None:
                context.launch_configurations['xparo_secret_key'] = argument
            params = [p for p in evaluate_parameters(context, node._Node__parameters) if isinstance(p, dict)][0]
            return params['xparo_secret_key']
        os.environ.pop('XPARO_SECRET_KEY', None)
        print('NONE', repr(key()))
        os.environ['XPARO_SECRET_KEY'] = 'from-env'
        print('ENV', repr(key()))
        print('ARG', repr(key('from-arg')))
    """ % str(tmp_path))
    assert result.returncode == 0, result.stderr[-2000:]
    assert "NONE ''" in result.stdout and "ENV 'from-env'" in result.stdout and "ARG 'from-arg'" in result.stdout


def test_the_in_place_restart_works_on_python_3_8(monkeypatch, tmp_path):
    """Foxy runs Python 3.8, which has no sys.orig_argv (the OTA restart re-executes the node with it)."""
    pytest.importorskip("rclpy")
    from unittest.mock import patch
    with patch("ament_index_python.packages.get_package_share_directory", return_value=str(tmp_path)):
        from xparo import xparo_ros
    monkeypatch.delattr(sys, "orig_argv", raising=False)
    monkeypatch.setitem(sys.modules, "__main__", types.ModuleType("__main__"))  # a console script, not `-m`
    monkeypatch.setattr(sys, "argv", ["/ws/install/xparo/lib/xparo/xparo_ros", "--ros-args", "-p", "a:=1"])
    assert xparo_ros.restart_command() == [sys.executable, "/ws/install/xparo/lib/xparo/xparo_ros", "--ros-args",
                                           "-p", "a:=1"]


def test_robot_info_is_sent_when_the_location_lookup_answers_with_a_web_page(tmp_path, monkeypatch):
    """A captive portal / proxy page instead of ip-api.com's JSON. requests < 2.27 (Ubuntu 20.04 and 22.04, so
    Foxy and Humble) raises the plain json.JSONDecodeError for it, which send_robot_info did not catch."""
    import json
    from unittest.mock import MagicMock, patch
    from xparo.database import XP_Database
    monkeypatch.delenv("XPARO_NO_IP_LOOKUP", raising=False)
    monkeypatch.delenv("XPARO_LOCATION", raising=False)
    db = XP_Database(xparo_database_size=80, xparo_database_path=str(tmp_path), xparo_website_url="http://127.0.0.1:8000",
                     BAG_DIR=str(tmp_path / "bags"), record_bags=False)
    page = MagicMock(status_code=200)
    page.json.side_effect = json.JSONDecodeError("Expecting value", "<html>", 0)
    sent = MagicMock()
    with patch("xparo.database.requests.get", return_value=page), patch.object(db, "trigger_log_update"):
        db.send_robot_info(sent)
    assert sent.called


def test_the_websocket_handlers_work_with_ubuntu_20_04s_websocket_client():
    """python3-websocket 0.53 (Ubuntu 20.04, ROS 2 Foxy) dispatches like this: a bound method gets no WebSocketApp
    argument. The robot's handlers all take one, so it never connected on Foxy."""
    import inspect
    from unittest.mock import MagicMock, patch
    from xparo.transports import django_ws

    def dispatch_like_0_53(app, callback, *args):
        return callback(*args) if inspect.ismethod(callback) else callback(app, *args)

    received = []
    transport = django_ws.DjangoWsTransport("secret", "proj-ws-053", on_message=lambda *a: received.append(a),
                                            on_connected=MagicMock(), environment="local")
    created = {}

    def fake_app(url, **callbacks):
        created.update(callbacks)
        transport._closed = True  # one attempt only
        return MagicMock()
    with patch.object(django_ws, "Xparo_socket", side_effect=fake_app):
        transport._run_websocket_loop()
    app = MagicMock()
    dispatch_like_0_53(app, created["on_open"])
    assert transport.websocket_connected or transport._opened
    dispatch_like_0_53(app, created["on_message"], '{"x": 1}')
    assert received == [(app, '{"x": 1}')]
    dispatch_like_0_53(app, created["on_error"], OSError("refused"))
    dispatch_like_0_53(app, created["on_close"])


def test_the_cmake_build_does_not_need_ament_target_dependencies():
    """ROS 2 Rolling (and Lyrical) removed ament_target_dependencies: `colcon build` stopped at
    "Unknown CMake command" there. Every use has to sit behind if(COMMAND ament_target_dependencies)."""
    cmake = open(os.path.join(PACKAGE, "CMakeLists.txt")).read()
    lines = [line.strip() for line in cmake.splitlines() if not line.strip().startswith("#")]
    guarded = False
    for line in lines:
        if line.startswith("if(COMMAND ament_target_dependencies)"):
            guarded = True
        elif line.startswith("endif()"):
            guarded = False
        elif line.startswith("ament_target_dependencies("):
            assert guarded, "ament_target_dependencies( outside if(COMMAND ament_target_dependencies)"


def test_ros_loggers_are_called_with_warning_not_warn():
    """rclpy's RcutilsLogger.warn (an old alias) is gone in ROS 2 Rolling / Lyrical: every get_logger().warn(...)
    raised AttributeError there and the node crash-looped under ros2 launch. warning() exists back to Foxy."""
    offenders = []
    for root, dirs, files in os.walk(os.path.join(PACKAGE, "xparo")):
        dirs[:] = [d for d in dirs if d != "__pycache__"]
        for f in files:
            if f.endswith(".py"):
                path = os.path.join(root, f)
                for number, line in enumerate(open(path, encoding="utf-8"), 1):
                    if ".warn(" in line and "warnings.warn(" not in line:
                        offenders.append("%s:%d" % (os.path.relpath(path, PACKAGE), number))
    assert offenders == []


def test_pip_ships_every_python_folder_of_the_package():
    """pyproject.toml's packages.find takes a folder only when it has __init__.py: a new sub-folder of .py files
    without one would be left out of `pip install` (and of no-ROS robots) while colcon still installs it."""
    missing = []
    for root, dirs, files in os.walk(os.path.join(PACKAGE, "xparo")):
        dirs[:] = [d for d in dirs if d != "__pycache__"]
        if any(f.endswith(".py") for f in files) and "__init__.py" not in files:
            missing.append(os.path.relpath(root, PACKAGE))
    assert missing == []
    pyproject = open(os.path.join(PACKAGE, "pyproject.toml")).read()
    for dep in open(os.path.join(PACKAGE, "requirements.txt")).read().split():
        assert '"%s' % dep in pyproject
    # py_trees >= 2.5 does not import on Python 3.8 and pip would still pick it there (XA1 matrix, python:3.8-slim)
    assert "\"py_trees<2.5; python_version < '3.9'\"" in pyproject


def test_no_syntax_newer_than_python_3_8():
    """ROS 2 Foxy runs Python 3.8 (Ubuntu 20.04)."""
    for root, dirs, files in os.walk(PACKAGE):
        dirs[:] = [d for d in dirs if d not in ("__pycache__", ".git", "build", "install", "log")]
        for f in files:
            if f.endswith(".py"):
                path = os.path.join(root, f)
                ast.parse(open(path, encoding="utf-8").read(), path, feature_version=(3, 8))
