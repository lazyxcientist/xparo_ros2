"""Covers Phase 2's engine.py fixes: the eval() RCE is gone, record_bags/
BAG_DIR reach XP_Database correctly through the constructor (not as
post-construction attributes that arrived too late to matter), and
REST_API_TOKEN is actually routed to the handler that already existed for
it in database.py but was never reachable.
"""
import json
from unittest.mock import MagicMock, patch

import pytest


def _make_engine(**kwargs):
    from xparo.engine import Engine
    kwargs.setdefault("connection_type", "offline")
    return Engine("secret", "proj-engine-test", **kwargs)


# 2026-09-29 stress test finding F2 (MEDIUM): tmp_folder used to be the
# bare relative path "." -- xparo_database_path (log_pointers.json, the
# send_later outbox) and the default BAG_DIR ended up wherever the process
# happened to be launched from, so the same robot could silently read/write
# a different location on every restart depending on the launching shell's
# cwd. Both must now be absolute and independent of cwd.
def test_database_path_and_default_bag_dir_are_absolute_regardless_of_cwd():
    import os

    original_cwd = os.getcwd()
    try:
        os.chdir("/tmp")
        engine = _make_engine()
    finally:
        os.chdir(original_cwd)

    assert os.path.isabs(engine.local_database.xparo_database_path)
    assert os.path.isabs(engine.BAG_DIR)
    assert not engine.local_database.xparo_database_path.startswith("/tmp")
    assert not engine.BAG_DIR.startswith("/tmp")


def test_database_path_is_the_same_regardless_of_which_cwd_launched_it():
    """The exact confirmed bug: launching from two different working
    directories used to produce two disjoint "./xparo/<project_id>/"
    trees for the identical robot/project."""
    import os

    original_cwd = os.getcwd()
    try:
        os.chdir("/tmp")
        engine_a = _make_engine()
        os.chdir(os.path.expanduser("~"))
        engine_b = _make_engine()
    finally:
        os.chdir(original_cwd)

    assert engine_a.local_database.xparo_database_path == engine_b.local_database.xparo_database_path
    assert engine_a.BAG_DIR == engine_b.BAG_DIR


def test_eval_key_is_not_specially_handled():
    """The old `elif k=="eval": return eval(val)` branch is gone -- an
    "eval" key now falls through to call_message like any other unknown
    key, and critically is never passed to Python's eval().
    """
    engine = _make_engine()
    received = []
    engine.call_message = lambda message, **kwargs: received.append(message)

    # If eval() were still wired up, this would execute os.system and blow
    # up the test run -- the point of the test is that it doesn't.
    engine.on_ws_message('ws', {"eval": "__import__('os').system('true')"})

    assert received == [{"eval": "__import__('os').system('true')"}]


def test_record_bags_true_reaches_orchestrator_construction():
    with patch('xparo.database.BlackboxOrchestrator') as mock_orchestrator_cls, \
         patch('xparo.database.signal.signal'), \
         patch('xparo.database.Thread'):
        engine = _make_engine(record_bags=True, BAG_DIR='/tmp/custom-bag-dir')
        assert engine.local_database.orchestrator is mock_orchestrator_cls.return_value
        # BAG_DIR must be the constructor-supplied one, not the Engine
        # default -- this is the exact bug the constructor-ordering fix
        # closes (BAG_DIR used to only take effect if set *before*
        # XP_Database/BlackboxOrchestrator were constructed).
        mock_orchestrator_cls.assert_called_once()
        assert mock_orchestrator_cls.call_args.args[2] == '/tmp/custom-bag-dir'


def test_record_bags_false_does_not_construct_orchestrator():
    with patch('xparo.database.BlackboxOrchestrator') as mock_orchestrator_cls:
        engine = _make_engine(record_bags=False)
        assert engine.local_database.orchestrator is None
        mock_orchestrator_cls.assert_not_called()


def test_rest_api_token_reaches_dashboard_receive_handler():
    """database.py's dashboard_receive already had a correct REST_API_TOKEN
    handler; on_ws_message's dispatch loop just never routed the key to it.
    """
    engine = _make_engine()
    engine.local_database.orchestrator = MagicMock()

    engine.on_ws_message('ws', {"REST_API_TOKEN": "  tok-123  "})

    assert engine.local_database.orchestrator.API_TOKEN == "tok-123"
    engine.local_database.orchestrator._process_uploads.assert_called_once()


def test_rest_api_token_is_a_noop_without_an_orchestrator():
    engine = _make_engine()
    assert engine.local_database.orchestrator is None
    # Must not raise even though there's nothing to arm.
    engine.on_ws_message('ws', {"REST_API_TOKEN": "tok-123"})


# ------------------------------------------------------------------
# Phase 4: remote_ops.py wiring into on_ws_message's dispatch table.
# remote_ops.py's own tests (test_remote_ops.py) cover the handler bodies
# in isolation; these cover that engine.py actually calls them with the
# right arguments and adapts send_response (dict) <-> private_send (JSON
# string) correctly.
# ------------------------------------------------------------------
def test_default_transport_is_django_ws():
    from xparo.transports.django_ws import DjangoWsTransport
    engine = _make_engine()
    assert isinstance(engine.transport, DjangoWsTransport)


def test_xparo_transport_tethered_tcp_selects_that_transport():
    from xparo.transports.tethered_tcp import TetheredTcpTransport
    # No Django to talk to over this transport (that's the whole reason it
    # exists) -- must not crash XP_Database's construction, which is what
    # this is really testing: getattr(self.transport, 'website_base_url',
    # None) has to tolerate a transport that doesn't define that attribute
    # at all (unlike DjangoWsTransport).
    engine = _make_engine(xparo_transport="tethered_tcp")
    assert isinstance(engine.transport, TetheredTcpTransport)
    assert not hasattr(engine.transport, 'website_base_url')


def test_run_command_dispatches_to_remote_ops(tmp_path):
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"RUN_COMMAND": {"command": "echo hi", "request_id": "r1", "timeout": 5}})
    # Runs in its own thread (matches the original -- must never block the
    # dispatch loop) -- give it a moment to finish and reply.
    import time
    for _ in range(50):
        if sent:
            break
        time.sleep(0.05)

    assert len(sent) == 1
    import json
    result = json.loads(sent[0])["COMMAND_RESULT"]
    assert result["request_id"] == "r1"
    assert result["success"] is True
    assert "hi" in result["output"]


def test_run_command_empty_command_replies_immediately_no_thread():
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"RUN_COMMAND": {"command": "   ", "request_id": "r2"}})

    import json
    assert len(sent) == 1
    assert json.loads(sent[0])["COMMAND_RESULT"]["output"] == "(empty command)"


def test_teleop_dispatches_to_remote_ops_and_publishes_joy():
    engine = _make_engine()
    joy_calls = []
    engine.joy_publish = lambda axes, buttons: joy_calls.append((axes, buttons))
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"TELEOP": {"axes": [1.0], "buttons": []}})

    assert len(joy_calls) == 1
    axes, buttons = joy_calls[0]
    assert len(axes) == 4 and len(buttons) == 3  # padded, see remote_ops.MIN_JOY_*
    import json
    assert json.loads(sent[0]) == {"TELEOP_ACK": {"success": True}}


def test_list_files_dispatches_against_engine_transfer_dir(tmp_path):
    engine = _make_engine()
    engine.transfer_dir = str(tmp_path)
    engine.file_transfer = __import__('xparo.remote_ops', fromlist=['FileTransferSession']).FileTransferSession(str(tmp_path))
    (tmp_path / "readme.txt").write_text("hi")
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"LIST_FILES": {}})

    import json
    tree = json.loads(sent[0])["FILE_LIST"]["tree"]
    assert tree[0]["name"] == "readme.txt"


def test_delete_file_dispatches_against_engine_transfer_dir(tmp_path):
    engine = _make_engine()
    engine.transfer_dir = str(tmp_path)
    (tmp_path / "doomed.txt").write_text("bye")
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"DELETE_FILE": {"path": "doomed.txt"}})

    import json
    ack = json.loads(sent[0])["DELETE_ACK"]
    assert ack["success"] is True
    assert not (tmp_path / "doomed.txt").exists()


def test_file_transfer_upload_round_trip_through_engine(tmp_path):
    import base64
    import json
    engine = _make_engine()
    engine.transfer_dir = str(tmp_path)
    from xparo import remote_ops
    engine.file_transfer = remote_ops.FileTransferSession(str(tmp_path))
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"FILE_REQ": {"filename": "up.bin", "direction": "upload", "size": 5}})
    engine.on_ws_message('ws', {"FILE_CHUNK": {"data": base64.b64encode(b"hello").decode()}})
    engine.on_ws_message('ws', {"FILE_COMPLETE": {}})

    assert (tmp_path / "up.bin").read_bytes() == b"hello"
    last = json.loads(sent[-1])
    assert last["FILE_COMPLETE"]["received"] == 5


# ------------------------------------------------------------------
# Fleet-management popups ported from the AUV GCS -- dispatch wiring only
# (remote_ops.py's own tests cover the handler bodies in isolation).
# ------------------------------------------------------------------
class _FakeBtNode:
    """Stands in for the real rclpy Node (Xparo) engine.bt_executor.node
    points at -- exposes just enough for GET_ROS2_TOPICS/rosbag/
    diagnostics dispatch to find what they're looking for."""
    def __init__(self, rosbag_control=None, topics=None, diagnostics_aggregator=None, rosout_watcher=None):
        self.rosbag_control = rosbag_control
        self._topics = topics or []
        self.diagnostics_aggregator = diagnostics_aggregator
        self.rosout_watcher = rosout_watcher

    def get_topic_names_and_types(self):
        return self._topics


class _FakeBtExecutor:
    def __init__(self, node):
        self.node = node


def test_run_command_passes_max_lines_through(tmp_path):
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"RUN_COMMAND": {
        "command": "python3 -c \"[print(i) for i in range(50)]\"", "request_id": "r3", "max_lines": 5,
    }})

    import time
    for _ in range(50):
        if sent:
            break
        time.sleep(0.05)
    import json
    result = json.loads(sent[0])["COMMAND_RESULT"]
    assert result["max_lines"] == 5
    assert len(result["output"].splitlines()) == 5


def test_reboot_robot_dispatches_to_remote_ops(tmp_path):
    from unittest.mock import patch
    import subprocess as _subprocess
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    with patch('xparo.remote_ops.subprocess.run') as mock_run:
        mock_run.return_value = _subprocess.CompletedProcess(
            args=[], returncode=1, stdout="", stderr="a password is required",
        )
        engine.on_ws_message('ws', {"REBOOT_ROBOT": {}})
        import time
        for _ in range(50):
            if sent:
                break
            time.sleep(0.05)

    import json
    result = json.loads(sent[0])["REBOOT_RESULT"]
    assert result["success"] is False
    assert result["needs_password"] is True


def test_get_ros2_topics_dispatches_against_bt_executor_node():
    engine = _make_engine()
    engine.bt_executor = _FakeBtExecutor(_FakeBtNode(topics=[("/foo", ["std_msgs/msg/String"])]))
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_ROS2_TOPICS": {}})

    import json
    topics = json.loads(sent[0])["ROS2_TOPICS"]["topics"]
    assert topics == [{"name": "/foo", "types": ["std_msgs/msg/String"]}]


def test_get_ros2_topics_with_no_bt_executor_returns_empty_list():
    engine = _make_engine()
    assert engine.bt_executor is None
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_ROS2_TOPICS": {}})

    import json
    assert json.loads(sent[0]) == {"ROS2_TOPICS": {"topics": []}}


def test_get_rosbag_status_reads_the_live_rosbag_control_off_bt_executor_node():
    from xparo import remote_ops
    engine = _make_engine()
    control = type("FakeControl", (), {"state": "writing", "recorder_alive": True})()
    engine.bt_executor = _FakeBtExecutor(_FakeBtNode(rosbag_control=control))
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_ROSBAG_STATUS": {}})

    import json
    status = json.loads(sent[0])["ROSBAG_STATUS"]
    assert status["state"] == "writing"
    assert status["recorder_alive"] is True


def test_get_rosbag_status_with_no_bt_executor_reports_unavailable():
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_ROSBAG_STATUS": {}})

    import json
    status = json.loads(sent[0])["ROSBAG_STATUS"]
    assert status["state"] == "unavailable"
    assert status["recorder_alive"] is False


def test_start_stop_save_rosbag_dispatch_to_the_live_control():
    class FakeControl:
        state = "closed"
        recorder_alive = True
        def __init__(self):
            self.calls = []
        def handle_start(self):
            self.calls.append("start")
            self.state = "writing"
        def handle_stop(self, on_done=None):
            self.calls.append("stop")
            self.state = "closed"

    control = FakeControl()
    engine = _make_engine()
    engine.bt_executor = _FakeBtExecutor(_FakeBtNode(rosbag_control=control))
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"START_ROSBAG": {}})
    engine.on_ws_message('ws', {"SAVE_ROSBAG": {}})  # alias for stop
    engine.on_ws_message('ws', {"STOP_ROSBAG": {}})

    assert control.calls == ["start", "stop", "stop"]
    import json
    actions = [json.loads(m)["ROSBAG_ACTION_RESULT"]["action"] for m in sent]
    assert actions == ["start", "save", "stop"]


def _health_node(tracker=None, aggregator=None, rosbag_control=None):
    """A fake Xparo node carrying a real ProblemTracker/aggregator."""
    from xparo.health import ProblemTracker
    tracker = tracker or ProblemTracker()
    aggregator = aggregator or _make_diagnostics_aggregator()
    node = _FakeBtNode(rosbag_control=rosbag_control, diagnostics_aggregator=aggregator)
    node.problem_tracker = tracker
    return node, tracker, aggregator


def test_watch_error_logs_sends_the_board_now_and_on_every_flush_until_unwatched():
    engine = _make_engine()
    node, tracker, aggregator = _health_node()
    engine.bt_executor = _FakeBtExecutor(node)
    engine.transport.websocket_connected = True
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(json.loads(message))

    engine.on_ws_message('ws', {"WATCH_ERROR_LOGS": {}})
    assert [m for m in sent if "DIAGNOSTICS_SNAPSHOT" in m]
    assert "xparo: task engine" in sent[0]["DIAGNOSTICS_SNAPSHOT"]["components"]

    sent.clear()
    engine.flush_health()
    assert [m for m in sent if "DIAGNOSTICS_SNAPSHOT" in m]

    engine.on_ws_message('ws', {"UNWATCH_ERROR_LOGS": {}})
    sent.clear()
    engine.flush_health()
    assert not [m for m in sent if "DIAGNOSTICS_SNAPSHOT" in m]


def test_flush_health_batches_new_and_repeated_problems_with_counts():
    engine = _make_engine()
    node, tracker, _ = _health_node()
    engine.bt_executor = _FakeBtExecutor(node)
    engine.transport.websocket_connected = True
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(json.loads(message))
    for _ in range(3):
        tracker.record_log('nav2', 'error', 'costmap failed')

    engine.flush_health()
    report = [m["PROBLEMS_REPORT"] for m in sent if "PROBLEMS_REPORT" in m]
    assert len(report) == 1
    assert report[0]["entries"] == [{"source": "log", "name": "nav2", "level": "error", "message": "costmap failed",
                                     "count_delta": 3, "active": None, "hardware_id": ""}]
    sent.clear()
    engine.flush_health()
    assert not [m for m in sent if "PROBLEMS_REPORT" in m]  # nothing new


def test_flush_health_holds_problems_while_disconnected():
    engine = _make_engine(connection_type="websocket")
    node, tracker, _ = _health_node()
    engine.bt_executor = _FakeBtExecutor(node)
    engine.transport.websocket_connected = False
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)
    tracker.record_log('nav2', 'error', 'costmap failed')
    engine.flush_health()
    assert sent == []
    engine.transport.websocket_connected = True
    engine.flush_health()
    assert json.loads(sent[0])["PROBLEMS_REPORT"]["entries"][0]["count_delta"] == 1


def test_unwatch_error_logs_is_safe_without_a_node():
    engine = _make_engine()
    engine.on_ws_message('ws', {"UNWATCH_ERROR_LOGS": {}})


def test_watch_error_logs_with_no_bt_executor_is_a_safe_noop():
    engine = _make_engine()
    engine.on_ws_message('ws', {"WATCH_ERROR_LOGS": {}})  # must not raise
    engine.on_ws_message('ws', {"UNWATCH_ERROR_LOGS": {}})  # must not raise


def test_get_live_status_dispatches_to_remote_ops(tmp_path):
    engine = _make_engine()
    engine.local_database.get_smart_resource_consumption = lambda: {
        "cpu_avg_percent": 10.0, "ram_used_percent": 20.0, "disk_used_percent": 30.0, "gpu_percent": None,
    }
    engine.local_database.get_cpu_temperature = lambda: 55.5
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_LIVE_STATUS": {}})
    import time
    for _ in range(50):
        if sent:
            break
        time.sleep(0.05)

    import json
    status = json.loads(sent[0])["LIVE_STATUS"]
    assert status["cpu_percent"] == 10.0
    assert status["temp_c"] == 55.5
    assert status["uptime_seconds"] >= 0
    assert "battery" not in status


def test_persisted_credential_is_scoped_to_project_id(tmp_path):
    """Found via a real local-testing session: credential.json used to
    store just {"value": ...}, with no notion of which project it was
    issued for -- so a credential persisted while testing against project
    A kept getting silently used (and silently overriding a freshly
    supplied xparo_secret_key) when later pointed at unrelated project B,
    producing a confusing 403 with no indication the new secret was never
    actually tried. A credential must only be reused for the exact
    project_id it was issued under.
    """
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine.project_id = "project-a"

    engine._persist_credential("secret-for-project-a")
    assert engine._load_persisted_credential() == "secret-for-project-a"

    engine.project_id = "project-b"
    assert engine._load_persisted_credential() is None

    engine.project_id = "project-a"
    assert engine._load_persisted_credential() == "secret-for-project-a"


def test_persist_credential_writes_the_project_id_alongside_the_value(tmp_path):
    import json as json_module
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine.project_id = "proj-engine-test"

    engine._persist_credential("some-secret")

    with open(engine.xparo_credential_path) as f:
        stored = json_module.load(f)
    assert stored == {"value": "some-secret", "project_id": "proj-engine-test"}


def test_persist_credential_restricts_file_permissions_to_owner_only(tmp_path):
    """Finding F3 (LOW): confirmed live -- credential.json (this robot's
    live auth secret) was written with default open() permissions (0644,
    world-readable), unlike an SSH key or any other on-disk credential."""
    import os
    import stat

    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")

    engine._persist_credential("some-secret")

    mode = stat.S_IMODE(os.stat(engine.xparo_credential_path).st_mode)
    assert mode == 0o600


def test_persisted_credential_wires_the_fallback_callback_into_the_transport():
    """Only a connection actually using a *persisted* credential should get
    a way to fall back -- see _fall_back_to_raw_secret's own docstring for
    why a raw xparo_secret_key launch argument has nothing to fall back to
    (a genuinely wrong/revoked secret should just keep failing normally).
    """
    with patch('xparo.engine.Engine._load_persisted_credential', return_value='persisted-secret'):
        engine = _make_engine()
    assert engine.transport.on_persisted_credential_rejected == engine._fall_back_to_raw_secret


def test_raw_secret_key_does_not_wire_the_fallback_callback():
    with patch('xparo.engine.Engine._load_persisted_credential', return_value=None):
        engine = _make_engine()
    assert engine.transport.on_persisted_credential_rejected is None


def test_fall_back_to_raw_secret_keeps_the_file_and_replaces_the_transport(tmp_path):
    """Regression test for a bug confirmed live: a persisted ROBOT_CREDENTIAL
    that the server no longer accepts (its row reset/rotated, or -- the
    2026-10-31 field test's case -- the key it was issued with frozen)
    gets a 403, and a perfectly valid xparo_secret_key argument would never
    get tried without this recovering on its own. Covers the actual
    recovery: the dead transport is closed (not left retrying alongside
    the new one), and a fresh transport is built from the *original*
    secret_key argument and told to connect. The file is KEPT (it used to
    be deleted here, which turned a temporary key freeze into a robot that
    could only sign in with a key typed on site -- CHAOS-6): a frozen key
    is accepted again once unfrozen, and a reset credential is replaced by
    the server's next ROBOT_CREDENTIAL.
    """
    import os

    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine._persist_credential("stale-value")
    assert os.path.exists(engine.xparo_credential_path)

    old_transport = engine.transport
    old_transport.close = MagicMock()

    with patch('xparo.engine.DjangoWsTransport') as mock_transport_cls:
        new_transport = mock_transport_cls.return_value
        engine._fall_back_to_raw_secret()

    old_transport.close.assert_called_once()
    assert os.path.exists(engine.xparo_credential_path)
    assert engine._using_persisted_credential is False
    mock_transport_cls.assert_called_once()
    # "secret" is _make_engine()'s raw secret_key -- the whole point is
    # this must be the constructor argument, never the stale persisted one.
    assert mock_transport_cls.call_args.args[0] == "secret"
    assert mock_transport_cls.call_args.args[1] == engine.project_id
    new_transport.connect.assert_called_once()
    assert engine.transport is new_transport


def _make_diagnostics_aggregator():
    """A real DiagnosticsAggregator against a trivial subscription-
    recording stub node (mirrors test_diagnostics_aggregator.py's own
    FakeNode) -- real execution over a hand-rolled fake aggregator."""
    pytest.importorskip("diagnostic_msgs")  # ROS 2 only; the Engine without ROS has no diagnostics aggregator
    from xparo.diagnostics_aggregator import DiagnosticsAggregator

    class _StubNode:
        def create_subscription(self, *a, **k):
            return MagicMock()

    return DiagnosticsAggregator(_StubNode())


def test_get_diagnostics_snapshot_dispatches_against_bt_executor_node():
    engine = _make_engine()
    aggregator = _make_diagnostics_aggregator()
    # A name GET_DIAGNOSTICS_SNAPSHOT's own _refresh_self_diagnostics call
    # (real psutil disk usage, no rosbag_control here) never touches --
    # simulates an entry that arrived over the real /diagnostics topic.
    aggregator.record_self_status('nav2/amcl', 'warn', 'localization degraded')
    engine.bt_executor = _FakeBtExecutor(_FakeBtNode(diagnostics_aggregator=aggregator))
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_DIAGNOSTICS_SNAPSHOT": {}})

    import json
    snapshot = json.loads(sent[0])["DIAGNOSTICS_SNAPSHOT"]
    assert snapshot["components"]["nav2/amcl"]["level"] == "warn"
    assert snapshot["overall_level"] == "warn"


def test_get_diagnostics_snapshot_with_no_bt_executor_reports_empty():
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    engine.on_ws_message('ws', {"GET_DIAGNOSTICS_SNAPSHOT": {}})

    import json
    assert json.loads(sent[0])["DIAGNOSTICS_SNAPSHOT"] == {"components": {}, "overall_level": None}


def test_get_xparo_version_reports_commit_and_distro():
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)

    import os
    with patch.object(engine.local_database, 'get_xparo_git_commit', return_value='abc123'), \
         patch.dict(os.environ, {'ROS_DISTRO': 'jazzy'}):
        engine.on_ws_message('ws', {"GET_XPARO_VERSION": {}})

    import json
    result = json.loads(sent[0])["XPARO_VERSION"]
    assert result == {"xparo_git_commit": "abc123", "ros_distro": "jazzy"}


def test_refresh_self_diagnostics_records_xparos_own_statuses():
    engine = _make_engine()
    aggregator = _make_diagnostics_aggregator()

    class _FakeRosbagControl:
        state = "writing"
        recorder_alive = True
        owns_launch_process = True

    engine.bt_executor = _FakeBtExecutor(_FakeBtNode(
        rosbag_control=_FakeRosbagControl(), diagnostics_aggregator=aggregator,
    ))

    engine._refresh_self_diagnostics()

    components = aggregator.snapshot()["components"]
    assert components["xparo: rosbag recorder"] == {**components["xparo: rosbag recorder"], "level": "ok", "message": "recording"}
    assert "xparo: disk usage" in components
    assert components["xparo: task engine"]["message"] == "idle"
    assert "xparo: dashboard connection" in components


def test_refresh_self_diagnostics_no_recorder_is_only_an_error_when_this_launch_started_one():
    """Reported bug: every robot without a recorder (record_bags:=false,
    the default) showed an overall "error" diagnostics level."""
    for owns, expected in ((False, "ok"), (True, "error")):
        engine = _make_engine()
        aggregator = _make_diagnostics_aggregator()

        class _FakeDeadRosbagControl:
            state = "unknown"
            recorder_alive = False
            owns_launch_process = owns

        engine.bt_executor = _FakeBtExecutor(_FakeBtNode(
            rosbag_control=_FakeDeadRosbagControl(), diagnostics_aggregator=aggregator,
        ))
        engine._refresh_self_diagnostics()
        assert aggregator.snapshot()["components"]["xparo: rosbag recorder"]["level"] == expected


def test_task_events_reach_the_hook_and_the_task_engine_status():
    engine = _make_engine()
    events = []
    engine.on_task_event = lambda kind, info: events.append((kind, info.get("task_title")))
    engine.transport.send = lambda message, command_for=None: None
    engine._task_started({"TASK_STARTED": {"task_id": "t1", "run_id": "r1", "task_title": "Deliver"}})
    running = dict((n, (lvl, msg)) for n, lvl, msg in engine.self_health_statuses())
    assert running["xparo: task engine"] == ("ok", "running: Deliver")

    engine._task_finished({"TASK_RESULT": {"task_id": "t1", "run_id": "r1", "success": False,
                                           "task_title": "Deliver", "explanation": "stuck"}})
    assert events == [("started", "Deliver"), ("finished", "Deliver")]
    after = dict((n, (lvl, msg)) for n, lvl, msg in engine.self_health_statuses())
    assert after["xparo: task engine"][0] == "warn" and "stuck" in after["xparo: task engine"][1]


def test_task_result_goes_through_the_retrying_send():
    engine = _make_engine()
    calls = []
    engine._send_important_dict = lambda payload: calls.append(payload)
    engine._task_finished({"TASK_RESULT": {"task_id": "t1", "run_id": "r1", "success": True}})
    assert calls and "TASK_RESULT" in calls[0]


def test_refresh_self_diagnostics_with_no_bt_executor_is_a_safe_noop():
    engine = _make_engine()
    engine._refresh_self_diagnostics()  # must not raise


def test_build_heartbeat_payload_includes_diagnostics_level():
    engine = _make_engine()
    aggregator = _make_diagnostics_aggregator()

    class _FakeRosbagControl:
        state = "closed"
        recorder_alive = True

    engine.bt_executor = _FakeBtExecutor(_FakeBtNode(
        rosbag_control=_FakeRosbagControl(), diagnostics_aggregator=aggregator,
    ))

    payload = engine._build_heartbeat_payload()

    assert payload["ROBOT_HEARTBEAT"]["device_id"] == engine.local_database.unique_id
    assert payload["ROBOT_HEARTBEAT"]["diagnostics_level"] in ("ok", "warn", "error", "stale")


def test_build_heartbeat_payload_diagnostics_level_is_none_with_no_bt_executor():
    engine = _make_engine()
    payload = engine._build_heartbeat_payload()
    assert payload["ROBOT_HEARTBEAT"]["diagnostics_level"] is None


def test_fall_back_to_raw_secret_tolerates_an_already_missing_file(tmp_path):
    """Defensive: if the file was already removed (e.g. by another process,
    or a previous call), this must not raise -- only ever meant to run
    once per Engine instance in practice (on_ws_error only fires the
    callback once), but should be safe regardless.
    """
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "does-not-exist.json")
    engine.transport.close = MagicMock()

    with patch('xparo.engine.DjangoWsTransport'):
        engine._fall_back_to_raw_secret()  # must not raise


# ------------------------------------------------------------------
# Wi-Fi / Bluetooth popups (connectivity.py)
# ------------------------------------------------------------------
def _wait_for(predicate, attempts=100):
    import time
    for _ in range(attempts):
        if predicate():
            return True
        time.sleep(0.02)
    return False


def test_get_wifi_networks_dispatches_with_rescan_flag():
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)
    with patch('xparo.connectivity.get_wifi_state', side_effect=lambda rescan=False: {"available": True, "rescan": rescan}):
        engine.on_ws_message('ws', {"GET_WIFI_NETWORKS": {"rescan": True}})
        assert _wait_for(lambda: sent)
    assert json.loads(sent[0])["WIFI_NETWORKS"] == {"available": True, "rescan": True}


def test_wifi_connect_result_uses_the_queued_important_send_and_reconnect_hook():
    """Switching networks can drop this very connection, so the result
    must be queued for retry, not fire-and-forget."""
    engine = _make_engine()
    captured = {}

    def fake_handle(req, send_response, is_server_reachable=None, on_network_changed=None):
        captured.update(req=req, send=send_response, reachable=is_server_reachable, changed=on_network_changed)

    with patch('xparo.connectivity.handle_wifi_connect', side_effect=fake_handle):
        engine.on_ws_message('ws', {"WIFI_CONNECT": {"ssid": "Lab", "request_id": "r1"}})
        assert _wait_for(lambda: captured)
    assert captured["req"] == {"ssid": "Lab", "request_id": "r1"}
    assert captured["send"] == engine._send_important_dict
    assert captured["reachable"] == engine._xparo_server_reachable
    assert captured["changed"] == engine._on_network_changed


def test_on_network_changed_forces_a_transport_reconnect():
    engine = _make_engine()
    engine.transport.force_reconnect = MagicMock()
    engine._on_network_changed()
    engine.transport.force_reconnect.assert_called_once_with()


def test_server_reachability_checks_the_transports_own_server():
    engine = _make_engine()
    with patch('xparo.connectivity.http_reachable', return_value=False) as reach:
        assert engine._xparo_server_reachable() is False
    reach.assert_called_once_with(engine.transport.website_base_url + '/')


def test_bluetooth_action_dispatches_to_connectivity():
    engine = _make_engine()
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(message)
    with patch('xparo.connectivity.detect_bluetooth', return_value={"available": False, "reason": "No Bluetooth adapter found on this robot."}):
        engine.on_ws_message('ws', {"BLUETOOTH_ACTION": {"action": "power_on", "request_id": "b1"}})
        assert _wait_for(lambda: sent)
    result = json.loads(sent[0])["BLUETOOTH_ACTION_RESULT"]
    assert result["request_id"] == "b1" and result["success"] is False
    assert result["message"] == "No Bluetooth adapter found on this robot."


def test_robot_info_reports_connectivity():
    engine = _make_engine()
    sent = []
    fake = {"wifi": {"available": False, "reason": "No Wi-Fi hardware found on this robot."},
            "bluetooth": {"available": True, "reason": "", "powered": True, "name": "bot"}}
    with patch('xparo.database.detect_connectivity', return_value=fake), \
         patch('xparo.database.requests.get', side_effect=__import__('requests').RequestException("offline")), \
         patch.object(engine.local_database, 'get_best_ip', return_value=("10.0.0.5", "lan")), \
         patch.object(engine.local_database, 'trigger_log_update'):
        engine.local_database.send_robot_info(sent.append)
    info = json.loads(sent[0])["ADD_robots_info"]
    assert info["data"]["connectivity"] == fake


def test_first_health_report_after_each_connect_is_a_full_one():
    engine = _make_engine()
    node, tracker, _ = _health_node()
    engine.bt_executor = _FakeBtExecutor(node)
    engine.transport.websocket_connected = True
    sent = []
    engine.transport.send = lambda message, command_for=None: sent.append(json.loads(message))
    engine.flush_health()
    reports = [m["PROBLEMS_REPORT"] for m in sent if "PROBLEMS_REPORT" in m]
    assert reports and reports[0]["full"] is True and reports[0]["entries"] == []
    sent.clear()
    engine.flush_health()
    assert not [m for m in sent if "PROBLEMS_REPORT" in m]
    engine.local_database.dashboard_receive = lambda *a, **k: None
    engine.send_initial_data()
    sent.clear()
    engine.flush_health()
    assert [m["PROBLEMS_REPORT"]["full"] for m in sent if "PROBLEMS_REPORT" in m] == [True]



def test_no_new_task_starts_while_an_ota_update_runs():
    from xparo import ota
    engine = _make_engine()
    results = []
    engine._send_important_dict = lambda payload: results.append(payload)
    assert ota._update_lock.acquire(blocking=False)
    try:
        engine._start_task_thread({"task_id": "t1", "run_id": "r1", "task_title": "Deliver"})
    finally:
        ota._update_lock.release()
    result = results[0]["TASK_RESULT"]
    assert result["outcome"] == "updating" and result["success"] is False and result["retryable"] is True


# ---- 2026-10-31 field test: ROSAPI-4, CHAOS-6/7, SANDEEP-5 -----------------

def test_only_unhandled_keys_reach_the_response_topic_never_tokens_or_env(tmp_path):
    """ROSAPI-4: `ros2 topic echo /xparo/response` during a connect showed
    the account's REST_API_TOKEN and the local.env contents -- the WHOLE
    server message went out whenever any one of its keys had no handler."""
    engine = _make_engine()
    engine.files["local_env"] = str(tmp_path / "local.env")
    received = []
    engine.call_message = lambda message, **kwargs: received.append(message)

    engine.on_ws_message('ws', {"status": "ok", "local_env": "SECRET=1", "REST_API_TOKEN": "tok-123",
                                "message": {"bot_response": "hi"}})

    assert received == [{"status": "ok", "message": {"bot_response": "hi"}}]


def test_a_key_that_looks_private_is_never_republished_even_without_a_handler():
    engine = _make_engine()
    received = []
    engine.call_message = lambda message, **kwargs: received.append(message)

    engine.on_ws_message('ws', {"NEW_API_TOKEN": "x", "robot_env": "y", "message": "m"})

    assert received == [{"message": "m"}]


def test_server_rejections_are_printed_with_their_explanation(capsys):
    """CHAOS-7: a retired robot / frozen key logged "server message: error"
    and nothing else."""
    engine = _make_engine()
    engine.call_message = lambda message, **kwargs: None
    engine.on_ws_message('ws', {"robot_retired": "This robot was retired from the project. Ask the owner."})
    assert "robot_retired: This robot was retired from the project" in capsys.readouterr().out


def test_an_empty_server_reply_prints_nothing(capsys):
    """SANDEEP-22: every heartbeat's empty REST reply printed a bare
    "server message: " -- thousands of them on a healthy robot, scrolling
    the real messages away."""
    engine = _make_engine()
    engine.call_message = lambda message, **kwargs: None
    capsys.readouterr()  # the start-up lines

    engine.on_ws_message('rest', {})
    assert capsys.readouterr().out == ""

    engine.on_ws_message('ws', {"update_success": 12})
    engine.on_ws_message('ws', {"error": "Log entry not found"})
    out = capsys.readouterr().out
    assert "server message: update_success" in out
    assert "XPARO server: error: Log entry not found" in out


def test_robot_serial_in_use_is_printed_with_its_explanation(capsys):
    """SANDEEP-13: a unit started with a serial another machine already
    uses printed only "server message: robot_serial_in_use" -- the
    server's sentence saying what to do never reached the terminal."""
    engine = _make_engine()
    engine.call_message = lambda message, **kwargs: None
    engine.on_ws_message('ws', {"robot_serial_in_use": "Serial CS-1002 is already registered to another machine. "
                                                       "Give this unit its own XPARO_DEVICE_ID."})
    out = capsys.readouterr().out
    assert "robot_serial_in_use: Serial CS-1002 is already registered to another machine" in out
    assert "XPARO_DEVICE_ID" in out


def test_the_live_banner_is_announced_only_once_the_server_accepts_the_robot():
    """AARAV-16: the socket opening isn't acceptance -- a refused robot's
    socket opens too, and the server answers other messages (log_updated)
    before its refusal. Only ADD_robots_info's accepted reply counts."""
    engine = _make_engine()
    engine.call_message = lambda message, **kwargs: None
    engine.transport = MagicMock()

    engine.on_ws_message('ws', {"message": "hi"})
    engine.on_ws_message('ws', {"robot_serial_in_use": "Serial CS-1002 is already registered"})
    engine.on_ws_message('ws', {"robot_credential_required": "This robot signs in with its own credential"})
    engine.transport.on_server_accepted.assert_not_called()

    engine.on_ws_message('ws', {"robot_info_added": 7})
    engine.transport.on_server_accepted.assert_called_once()


def test_a_rejected_persisted_credential_is_kept_on_disk(tmp_path):
    """CHAOS-6: the robot deleted its own credential.json on a 403, so a
    temporary key freeze left it able to sign in only with a secret key
    typed on site. It must fall back to the launch's key and keep the
    file for when the key is unfrozen."""
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine._persist_credential("cred-abc")
    engine.transport = MagicMock()

    with patch("xparo.engine.DjangoWsTransport") as transport_cls:
        engine._fall_back_to_raw_secret()

    assert json.loads((tmp_path / "credential.json").read_text())["value"] == "cred-abc"
    assert transport_cls.call_args.args[0] == "secret"  # the launch's xparo_secret_key
    assert transport_cls.call_args.kwargs["on_persisted_credential_rejected"] is None
    transport_cls.return_value.connect.assert_called_once()


def test_robot_credential_required_swaps_back_to_the_saved_credential(tmp_path):
    """SANDEEP-5: on the secret-key fallback the server answers
    robot_credential_required and then ignores the connection, and the
    robot sat there until someone restarted it. It now signs in again
    with its own credential after a wait that grows on every repeat."""
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine._persist_credential("cred-abc")
    engine.call_message = lambda message, **kwargs: None
    timers = []

    with patch("xparo.engine.threading.Timer",
               side_effect=lambda delay, fn: timers.append((delay, fn)) or MagicMock()):
        engine.on_ws_message('ws', {"robot_credential_required": "This robot signs in with its own credential"})
        engine.on_ws_message('ws', {"robot_credential_required": "again"})
    assert [delay for delay, _ in timers] == [5, 10]

    engine.transport = MagicMock()
    with patch("xparo.engine.DjangoWsTransport") as transport_cls:
        timers[0][1]()  # the swap itself
    assert transport_cls.call_args.args[0] == "cred-abc"
    assert transport_cls.call_args.kwargs["on_persisted_credential_rejected"] == engine._fall_back_to_raw_secret
    assert engine._using_persisted_credential is True
    transport_cls.return_value.connect.assert_called_once()

    # The second message's timer fires later: the credential is already in
    # use, so it must not tear that connection down and open another.
    with patch("xparo.engine.DjangoWsTransport") as transport_cls:
        timers[1][1]()
    transport_cls.assert_not_called()


def test_a_credential_issued_in_this_process_is_used_for_the_next_reconnect(tmp_path):
    """CHAOS-16: joined with the project secret, got ROBOT_CREDENTIAL, and
    the next reconnect still signed in with the secret -> robot_credential_
    required, a server-side sign-in error, a swap 5 s later."""
    engine = _make_engine(connection_type="websocket")  # transport made, never connected here
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine.call_message = lambda message, **kwargs: None
    assert "/secret/" in engine.transport.socket_full_url

    engine.on_ws_message('ws', {"ROBOT_CREDENTIAL": "cred-new"})

    assert json.loads((tmp_path / "credential.json").read_text())["value"] == "cred-new"
    assert "/ws/chatbot_api/cred-new/proj-engine-test/" in engine.transport.socket_full_url
    assert "/chatbot_api/cred-new/proj-engine-test/" in engine.transport.website_full_url
    # A 403 on that credential still falls back to the launch's secret key.
    assert engine.transport.on_persisted_credential_rejected == engine._fall_back_to_raw_secret
    assert engine._using_persisted_credential is True
    timers = []
    with patch("xparo.engine.threading.Timer", side_effect=lambda delay, fn: timers.append(delay) or MagicMock()):
        engine.on_ws_message('ws', {"robot_credential_required": "This robot signs in with its own credential"})
    assert timers == []  # nothing left to swap


def test_a_refused_project_key_goes_back_to_the_robots_own_credential(tmp_path, capsys):
    """CHAOS-23: on its own credential, launch key deleted, robot retired:
    the credential got a 403, the robot fell back to the (deleted) project
    key and retried only that, still 403 minutes after Restore, until
    someone restarted it on site. It now signs in with its own credential
    again after a wait that grows while both keep being refused."""
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")
    engine._persist_credential("cred-abc")
    forbidden = MagicMock()
    forbidden.status_code = 403
    timers = []

    with patch("xparo.engine.threading.Timer",
               side_effect=lambda delay, fn: timers.append((delay, fn)) or MagicMock()):
        engine._fall_back_to_raw_secret()  # retired: the credential got its 403
        assert "/secret/" in engine.transport.socket_full_url
        engine.transport.on_ws_error(None, forbidden)  # the project key is deleted
        assert "rejected the project secret key" in capsys.readouterr().out
        assert [delay for delay, _ in timers] == [5]

        timers[0][1]()  # the swap
        assert "/cred-abc/" in engine.transport.socket_full_url
        assert engine._using_persisted_credential is True

        # Still retired: the credential is refused, the project key too.
        engine.transport.on_ws_error(None, forbidden)
        assert "/secret/" in engine.transport.socket_full_url
        engine.transport.on_ws_error(None, forbidden)
        assert [delay for delay, _ in timers] == [5, 10]
        engine.transport.on_ws_error(None, forbidden)  # once per transport
        assert len(timers) == 2

        timers[1][1]()  # restored by now: the credential is served again
        assert "/cred-abc/" in engine.transport.socket_full_url
    engine.call_message = lambda message, **kwargs: None
    engine.on_ws_message('ws', {"robot_info_added": 7})
    assert engine._credential_retry_delay == 5


def test_a_refused_project_key_without_a_saved_credential_just_keeps_retrying(tmp_path):
    engine = _make_engine()
    engine.xparo_credential_path = str(tmp_path / "credential.json")  # never issued one
    forbidden = MagicMock()
    forbidden.status_code = 403
    with patch("xparo.engine.threading.Timer") as timer:
        engine.transport.on_ws_error(None, forbidden)
    timer.assert_not_called()
    assert "/secret/" in engine.transport.socket_full_url
