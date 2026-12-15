"""Covers rosbag_control.py's state machine -- ported from tethered_module's
rosbag_node.py, this is the highest-stakes logic in Phase 3 (a wrong state
determination means either silently not recording, or silently recording
into the wrong session). Uses a minimal fake rclpy Node/Client/Future
harness rather than a real ROS2 graph -- add_done_callback is invoked
synchronously (unlike real rclpy, which runs it on the executor), so the
full resync()/handle_start()/handle_stop() callback chains execute inline
and are directly assertable without spinning anything.
"""
import os
import time
from unittest.mock import MagicMock

import pytest

from xparo.rosbag_control import (
    RosbagControl, CLOSED, PAUSED, WRITING, UNKNOWN, is_any_rosbag_process_running,
    FIRST_CHECK_DELAY_SEC, SERVICE_WAIT_SEC, RECORDER_SERVICES_AVAILABLE, RECORDER_START_GRACE_SEC,
)

# Foxy / Humble / Kilted (and no ROS): RosbagControl refuses to start there -- test_ros_versions.py covers that.
# Jazzy, Lyrical and Rolling have the services: there a missing or broken rosbag2 fails loudly instead of skipping.
pytestmark = pytest.mark.skipif(
    not RECORDER_SERVICES_AVAILABLE and os.environ.get("ROS_DISTRO") not in ("jazzy", "lyrical", "rolling"),
    reason="this rosbag2 has no recorder Record service (Foxy, Humble, Kilted)")


class FakeFuture:
    def __init__(self, result=None, exception=None):
        self._result = result
        self._exception = exception

    def result(self):
        if self._exception:
            raise self._exception
        return self._result

    def add_done_callback(self, cb):
        cb(self)


class FakeClient:
    def __init__(self):
        self.calls = []
        self.responses = []  # list of FakeFuture, consumed in order
        self.service_available = True

    def queue_response(self, *futures):
        self.responses.extend(futures)
        return self

    def wait_for_service(self, timeout_sec=None):
        # Blocking inside the node's single executor thread froze the
        # whole xparo node -- RosbagControl must only ever use the
        # non-blocking service_is_ready().
        raise AssertionError("RosbagControl must not block on wait_for_service")

    def service_is_ready(self):
        return self.service_available

    def call_async(self, request):
        self.calls.append(request)
        if self.responses:
            return self.responses.pop(0)
        return FakeFuture(result=MagicMock())


class FakeNode:
    def __init__(self):
        self.clients = {}
        self.timers = []
        self.logger = MagicMock()
        self.destroyed_timers = []

    def create_client(self, srv_type, name):
        client = FakeClient()
        self.clients[name] = client
        return client

    def create_subscription(self, *args, **kwargs):
        return MagicMock()

    def create_publisher(self, *args, **kwargs):
        return MagicMock()

    def create_timer(self, period, callback):
        timer = MagicMock()
        self.timers.append((period, callback, timer))
        return timer

    def destroy_timer(self, timer):
        self.destroyed_timers.append(timer)

    def get_logger(self):
        return self.logger

    def fire_timers(self, period):
        """Fires (once) every recorded timer with this period."""
        for p, callback, _timer in list(self.timers):
            if p == period:
                callback()


def _discovery_response(running):
    return FakeFuture(result=MagicMock(running=running))


def _paused_response(paused):
    return FakeFuture(result=MagicMock(paused=paused))


def _init_runtime_state(control):
    control.state = UNKNOWN
    control.recorder_alive = False
    control._reported_reachable = None
    control._pending_start_until = None
    control._busy = False


def _make_control(bag_dir='/tmp/bags', start_mode='task', start_delay_seconds=0):
    """Constructs against a discovery-not-running response so __init__'s
    resync()->_boot_sequence()->handle_stop() boot sequence resolves to a
    clean CLOSED baseline with no further calls (the common, simplest
    case) -- tests that care about a different starting state reconfigure
    fake clients and call resync()/handle_start()/handle_stop() again
    explicitly. Defaults start_mode to 'task' (not RosbagControl's own
    'auto' default) specifically so this shared baseline never itself
    triggers an auto-start -- most existing tests assume a clean CLOSED
    baseline with zero record/resume calls made yet; see
    TestBootSequenceAutoStart below for the 'auto' behavior itself.
    """
    node = FakeNode()
    control = RosbagControl.__new__(RosbagControl)
    control.node = node
    control.bag_dir = bag_dir
    control.start_mode = start_mode
    control.start_delay_seconds = max(0, start_delay_seconds or 0)
    control._start_delay_timer = None
    control.owns_launch_process = True
    _init_runtime_state(control)
    from rosbag2_interfaces.srv import Record, Stop, Resume, Pause, SplitBagfile, IsPaused, IsDiscoveryRunning
    control.record_client = node.create_client(Record, '/rosbag2_recorder/record')
    control.stop_client = node.create_client(Stop, '/rosbag2_recorder/stop')
    control.resume_client = node.create_client(Resume, '/rosbag2_recorder/resume')
    control.pause_client = node.create_client(Pause, '/rosbag2_recorder/pause')
    control.split_client = node.create_client(SplitBagfile, '/rosbag2_recorder/split_bagfile')
    control.is_paused_client = node.create_client(IsPaused, '/rosbag2_recorder/is_paused')
    control.is_discovery_client = node.create_client(IsDiscoveryRunning, '/rosbag2_recorder/is_discovery_running')
    control.status_pub = MagicMock()
    control.alive_pub = MagicMock()
    control.is_discovery_client.queue_response(_discovery_response(False))
    control.resync(on_done=control._boot_sequence)
    return control


def test_resync_closed_when_discovery_not_running():
    control = _make_control()
    assert control.state == CLOSED
    # Boot-time handle_stop() must not have issued a real Stop call --
    # skip-if-already-closed is the whole point.
    assert control.stop_client.calls == []


def test_resync_writing_when_discovery_running_and_not_paused():
    control = _make_control()
    control.is_discovery_client.queue_response(_discovery_response(True))
    control.is_paused_client.queue_response(_paused_response(False))
    control.resync()
    assert control.state == WRITING


def test_resync_paused_when_discovery_running_and_paused():
    control = _make_control()
    control.is_discovery_client.queue_response(_discovery_response(True))
    control.is_paused_client.queue_response(_paused_response(True))
    control.resync()
    assert control.state == PAUSED


def test_resync_unknown_when_discovery_service_unreachable():
    control = _make_control()
    control.is_discovery_client.service_available = False
    control.resync()
    assert control.state == UNKNOWN
    assert control.recorder_alive is False


def test_boot_sequence_stops_a_session_left_open_at_launch():
    """The empirically-discovered fix: ros2 bag record always auto-opens a
    session at its own process launch (confirmed against a real Jazzy
    recorder) -- landing PAUSED, not CLOSED, even with --start-paused. If
    __init__ didn't close this out, the first real handle_start() would
    silently just Resume it (writing into the launch-time throwaway path)
    instead of opening a fresh, correctly-timestamped session.
    """
    node = FakeNode()
    from rosbag2_interfaces.srv import Record, Stop, Resume, Pause, SplitBagfile, IsPaused, IsDiscoveryRunning
    control = RosbagControl.__new__(RosbagControl)
    control.node = node
    control.bag_dir = '/tmp/bags'
    control.owns_launch_process = True
    _init_runtime_state(control)
    control.record_client = node.create_client(Record, '/rosbag2_recorder/record')
    control.stop_client = node.create_client(Stop, '/rosbag2_recorder/stop')
    control.resume_client = node.create_client(Resume, '/rosbag2_recorder/resume')
    control.pause_client = node.create_client(Pause, '/rosbag2_recorder/pause')
    control.split_client = node.create_client(SplitBagfile, '/rosbag2_recorder/split_bagfile')
    control.is_paused_client = node.create_client(IsPaused, '/rosbag2_recorder/is_paused')
    control.is_discovery_client = node.create_client(IsDiscoveryRunning, '/rosbag2_recorder/is_discovery_running')
    control.status_pub = MagicMock()
    control.alive_pub = MagicMock()

    # Simulate the real recorder's boot state: session open, paused.
    control.is_discovery_client.queue_response(_discovery_response(True))
    control.is_paused_client.queue_response(_paused_response(True))
    control.resync(on_done=control.handle_stop)

    assert len(control.stop_client.calls) == 1


def test_handle_start_from_closed_opens_a_new_timestamped_session():
    control = _make_control()
    assert control.state == CLOSED
    control.record_client.queue_response(FakeFuture(result=MagicMock(return_code=0, error_string='')))
    control.handle_start()

    assert len(control.record_client.calls) == 1
    uri = control.record_client.calls[0].uri
    assert uri.startswith('/tmp/bags/bag_')
    # Successful Record -> Resume, per handle_start's on_record_response.
    assert len(control.resume_client.calls) == 1


def test_handle_start_from_paused_resumes_without_opening_a_new_session():
    control = _make_control()
    control.is_discovery_client.queue_response(_discovery_response(True))
    control.is_paused_client.queue_response(_paused_response(True))
    control.resync()
    assert control.state == PAUSED

    control.handle_start()
    assert control.record_client.calls == []
    assert len(control.resume_client.calls) == 1


def test_handle_start_from_writing_is_a_noop():
    control = _make_control()
    control.is_discovery_client.queue_response(_discovery_response(True))
    control.is_paused_client.queue_response(_paused_response(False))
    control.resync()
    assert control.state == WRITING

    control.handle_start()
    assert control.record_client.calls == []
    assert control.resume_client.calls == []


def test_handle_start_from_unknown_retries_itself_after_resync():
    """A real gap this closes: start_recording() can be called (via
    BlackboxOrchestrator, from XP_Database.__init__) before the host
    node's executor has ever spun, i.e. before resync() has resolved
    anything -- handle_start() must not just give up in that case.
    """
    control = _make_control()
    control.state = UNKNOWN
    # First resync() call (triggered by handle_start) resolves CLOSED,
    # which should then retry handle_start() -> Record.
    control.is_discovery_client.queue_response(_discovery_response(False))
    control.record_client.queue_response(FakeFuture(result=MagicMock(return_code=0, error_string='')))

    control.handle_start()

    assert control.state == CLOSED  # resolved by the retried resync path
    assert len(control.record_client.calls) == 1
    assert len(control.resume_client.calls) == 1


def test_handle_start_record_rejected_does_not_call_resume():
    control = _make_control()
    assert control.state == CLOSED
    control.record_client.queue_response(
        FakeFuture(result=MagicMock(return_code=1, error_string='disk full'))
    )
    # resync() runs again after rejection -- keep it resolving CLOSED.
    control.is_discovery_client.queue_response(_discovery_response(False))

    control.handle_start()

    assert control.resume_client.calls == []


def test_handle_stop_from_closed_is_a_noop():
    control = _make_control()
    assert control.state == CLOSED
    control.handle_stop()
    assert control.stop_client.calls == []


def test_handle_stop_from_writing_calls_stop():
    control = _make_control()
    control.is_discovery_client.queue_response(_discovery_response(True))
    control.is_paused_client.queue_response(_paused_response(False))
    control.resync()
    assert control.state == WRITING

    control.handle_stop()
    assert len(control.stop_client.calls) == 1


class TestStopOnLyricalAndRolling:
    """XA1 matrix 2026-12-12, live in ros:lyrical / ros:rolling: their recorder's stop() no
    longer pauses (Jazzy's does), so after Stop is_discovery_running False + is_paused False --
    the reading resync() takes for a named-topics recording still WRITING. The node logged
    "VERIFICATION MISMATCH: expected closed ... reports writing", kept showing "recording",
    and skipped the next Start as "Already recording"."""

    def _writing(self):
        control = _make_control()
        control.is_discovery_client.queue_response(_discovery_response(True))
        control.is_paused_client.queue_response(_paused_response(False))
        control.resync()
        assert control.state == WRITING
        return control

    def test_stop_pauses_the_recorder_before_stopping_it(self):
        control = self._writing()
        order = []
        control.pause_client.call_async = lambda req: order.append('pause') or FakeFuture(result=MagicMock())
        control.stop_client.call_async = lambda req: order.append('stop') or FakeFuture(result=MagicMock())

        control.handle_stop()

        assert order == ['pause', 'stop']

    def test_a_recorder_without_the_pause_service_is_still_stopped(self):
        control = self._writing()
        control.pause_client.service_available = False

        control.handle_stop()

        assert control.pause_client.calls == [] and len(control.stop_client.calls) == 1

    def test_a_failed_pause_still_stops(self):
        control = self._writing()
        control.pause_client.queue_response(FakeFuture(exception=RuntimeError('recorder gone')))

        control.handle_stop()

        assert len(control.stop_client.calls) == 1

    def test_a_pause_that_never_answers_still_stops_once(self):
        """A recorder killed mid-call never answers the pause: _busy held the watchdog off and Stop was never
        sent. After SERVICE_WAIT_SEC it stops anyway -- once, even if the answer turns up later."""
        control = self._writing()
        callbacks = []

        class NeverAnswers(FakeFuture):
            def add_done_callback(self, cb):
                callbacks.append(cb)       # held: the answer hasn't come
        control.pause_client.queue_response(NeverAnswers())

        control.handle_stop()
        assert control.stop_client.calls == [] and control._busy

        control.node.fire_timers(SERVICE_WAIT_SEC)
        assert len(control.stop_client.calls) == 1 and not control._busy

        callbacks[0](FakeFuture(result=MagicMock()))   # the late answer
        assert len(control.stop_client.calls) == 1


class TestRecorderStartGrace:
    """Boot: the launch starts the recorder beside the node, and health reported 'recorder unreachable' (error)
    before its first answer -- one spurious problem on every start (XA1 review section 6)."""

    def _statuses(self, control):
        from xparo import health
        rosbag = {"alive": control.recorder_alive, "state": control.state,
                  "owns_launch_process": True, "starting": control.starting}
        return [s for s in health.self_statuses({"mode": "websocket", "connected": True}, rosbag, {}, None)
                if s[0] == health.SELF_PREFIX + 'rosbag recorder']

    def _fresh(self):
        control = _make_control()
        control.recorder_alive = False
        control.started_at = time.monotonic()
        control.ever_reachable = False
        return control

    def test_a_recorder_that_has_not_answered_yet_is_starting_not_an_error(self):
        control = self._fresh()
        assert control.starting
        assert self._statuses(control) == [('xparo: rosbag recorder', 'ok', 'waiting for the recorder to start')]

    def test_after_the_grace_period_it_is_an_error(self):
        control = self._fresh()
        control.started_at -= RECORDER_START_GRACE_SEC + 1
        assert not control.starting
        assert self._statuses(control)[0][1] == 'error'

    def test_once_it_has_answered_losing_it_is_an_error_at_once(self):
        control = self._fresh()
        control._note_reachable(True)
        control.recorder_alive = False
        control._note_reachable(False)
        assert not control.starting
        assert self._statuses(control)[0][1] == 'error'


class TestNamedTopicsRecording:
    """RO-17: `ros2 bag record /joy /diagnostics` stops topic discovery once
    both topics are subscribed and keeps writing -- checked live on Jazzy:
    is_discovery_running False + is_paused False while writing; after Stop
    False + True; Record while open -> return_code 1 'Recorder is already
    recording.'. The panel said "Not recording" and Stop/Save were off."""

    def test_a_recording_whose_discovery_stopped_is_writing_not_closed(self):
        control = _make_control()
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.is_paused_client.queue_response(_paused_response(False))

        control.resync()

        assert control.state == WRITING

    def test_stop_acts_on_it(self):
        control = _make_control()
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.is_paused_client.queue_response(_paused_response(False))
        control.resync()

        control.handle_stop()

        assert len(control.stop_client.calls) == 1

    def test_a_stopped_recorder_is_still_closed(self):
        control = _make_control()
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.is_paused_client.queue_response(_paused_response(True))

        control.resync()

        assert control.state == CLOSED

    def test_start_on_an_open_paused_session_resumes_it(self):
        control = _make_control()
        assert control.state == CLOSED
        control.record_client.queue_response(
            FakeFuture(result=MagicMock(return_code=1, error_string='Recorder is already recording.'))
        )

        control.handle_start()

        assert len(control.resume_client.calls) == 1


def test_split_disabled_via_control_cb_never_reaches_split_client():
    control = _make_control()
    msg = MagicMock(data='split')
    control.control_cb(msg)
    assert control.split_client.calls == []


class TestBootSequenceAutoStart:
    """Regression coverage for a real bug found live: record_bags:=true
    used to have TWO independent, uncoordinated actors both acting around
    boot -- RosbagControl.__init__'s own "close the launch-time throwaway
    session" cleanup, and XP_Database.__init__ separately calling
    start_recording() the moment Engine was constructed. Both chains are
    async with nothing serializing them, so whichever service call landed
    on the recorder last silently won -- confirmed live as a session
    opening, being told to resume, and then immediately being closed and
    compressed again by the constructor's own cleanup landing right after.
    _boot_sequence is the fix: auto-starting is now entirely
    RosbagControl's own decision, chained strictly *after* the cleanup is
    verified CLOSED, never racing a second, external start call (which no
    longer exists at all -- see database.py).
    """

    def _fire_pending_timer(self, node):
        """Simulate whichever _verify_after timer is currently pending
        firing -- FakeNode.create_timer only records (period, callback,
        timer), it never fires on its own."""
        period, callback, timer = node.timers[-1]
        callback()

    def _boot(self, control, start_mode, start_delay_seconds, discovery_running, paused=None):
        """_make_control() itself already ran (and fully resolved) one
        boot sequence during construction -- always with start_mode
        'task', so it never has side effects beyond leaving a clean
        baseline (see _make_control's own docstring). This simulates a
        *second*, independent boot scenario against that already-built
        object, with whatever start_mode/discovery state this test
        actually wants to exercise -- deliberately never passed into
        _make_control itself, since doing so once caused a confusing
        cascade of default-MagicMock-driven state transitions when the
        object's own internal boot happened to hit a rejected Record call.
        """
        control.start_mode = start_mode
        control.start_delay_seconds = start_delay_seconds
        control.is_discovery_client.queue_response(_discovery_response(discovery_running))
        if discovery_running:
            control.is_paused_client.queue_response(_paused_response(paused))
        control.resync(on_done=control._boot_sequence)

    def test_auto_start_with_no_delay_opens_a_fresh_session_only_after_the_boot_close_is_verified(self):
        control = _make_control()
        # Real recorder boot state: a session already open, paused (see
        # rosbag_control.py's own __init__ docstring on why).
        self._boot(control, start_mode='auto', start_delay_seconds=0, discovery_running=True, paused=True)

        # The boot-session close fires immediately -- exactly one Stop,
        # and critically NOT a Resume of the old session (that was the
        # bug: a concurrent handle_start() would have resumed it here).
        assert len(control.stop_client.calls) == 1
        assert control.resume_client.calls == []
        assert control.record_client.calls == []

        # Nothing opens a new session until the Stop is actually verified
        # CLOSED -- queue that verification's resync response, then fire
        # the pending timer to run it.
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.record_client.queue_response(FakeFuture(result=MagicMock(return_code=0, error_string='')))
        self._fire_pending_timer(control.node)

        assert control.state == CLOSED
        # _maybe_auto_start ran as the verify's on_done -- a fresh,
        # correctly-timestamped session is now open (Record, then Resume
        # to start writing), not a resume of the boot-time one.
        assert len(control.record_client.calls) == 1
        assert control.record_client.calls[0].uri.startswith('/tmp/bags/bag_')
        assert len(control.resume_client.calls) == 1

    def test_wait_for_task_mode_never_auto_starts(self):
        control = _make_control()
        self._boot(control, start_mode='task', start_delay_seconds=0, discovery_running=True, paused=True)

        control.is_discovery_client.queue_response(_discovery_response(False))
        self._fire_pending_timer(control.node)

        assert control.state == CLOSED
        assert control.record_client.calls == []
        assert control.resume_client.calls == []

    def test_auto_start_with_a_delay_waits_for_the_delay_timer_before_starting(self):
        control = _make_control()
        self._boot(control, start_mode='auto', start_delay_seconds=30, discovery_running=False)  # boot: already closed

        # Boot-session was already closed (handle_stop no-ops), so
        # _maybe_auto_start runs synchronously as resync's own on_done --
        # no stop call needed, but the start must still wait for the
        # configured delay, not fire immediately.
        assert control.record_client.calls == []
        delay_timers = [t for t in control.node.timers if t[0] == 30]
        assert len(delay_timers) == 1

        control.record_client.queue_response(FakeFuture(result=MagicMock(return_code=0, error_string='')))
        _, delayed_start_cb, _ = delay_timers[0]
        delayed_start_cb()

        assert len(control.record_client.calls) == 1


class TestOwnsLaunchProcess:
    """Regression coverage for a real bug found live: RosbagControl used
    to only ever be constructed at all when record_bags:=true (see
    xparo_ros.py's own fix), so a robot recording via a completely
    separate `ros2 bag record` invocation -- or via xparo_launch with
    record_bags left at its default False -- had nothing watching it.
    Fixed by always constructing RosbagControl and gating only the
    boot-time forced-stop/auto-start dance (which exists purely to clean
    up THIS launch's own throwaway boot session) behind
    owns_launch_process. These go through the real __init__ (unlike
    _make_control's __new__ bypass above), since owns_launch_process's
    branch lives inside __init__ itself.
    """

    def test_owns_launch_process_true_is_the_default_and_force_stops_a_session_left_open(self):
        node = FakeNode()
        # An unconfigured FakeClient's call_async falls back to
        # FakeFuture(result=MagicMock()) -- MagicMock().running/.paused
        # are both truthy, simulating "a session is already open and
        # writing" without needing to queue anything explicitly.
        control = RosbagControl(node, '/tmp/bags', start_mode='task')
        node.fire_timers(FIRST_CHECK_DELAY_SEC)  # the first check is deferred
        # A real Stop request was issued to close the boot-time session --
        # settling into CLOSED itself only happens once _verify_after's
        # delayed re-check timer fires (see the existing boot-sequence
        # tests above), not asserted here; the point of this test is that
        # owns_launch_process=True (the default) does try to close it.
        assert len(control.stop_client.calls) == 1

    def test_owns_launch_process_false_never_force_stops_an_existing_session(self):
        node = FakeNode()
        control = RosbagControl(node, '/tmp/bags', start_mode='task', owns_launch_process=False)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)  # the first check is deferred
        # resync() still ran (state reflects real detected reality)...
        assert control.state in (PAUSED, WRITING)
        # ...but nothing was ever stopped -- this session belongs entirely
        # to whatever external process opened it.
        assert control.stop_client.calls == []

    def test_owns_launch_process_false_never_auto_starts_even_with_start_mode_auto(self):
        node = FakeNode()
        control = RosbagControl(node, '/tmp/bags', start_mode='auto', owns_launch_process=False)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)  # the first check is deferred
        assert control.record_client.calls == []
        assert control.resume_client.calls == []

    def test_owns_launch_process_false_still_detects_a_closed_session(self):
        node = FakeNode()
        control = RosbagControl(node, '/tmp/bags', owns_launch_process=False)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)  # the first check is deferred
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.resync()
        assert control.state == CLOSED
        assert control.stop_client.calls == []


class TestNoRecorderRunning:
    """Regression coverage for "[ERROR] is_discovery_running service
    unreachable -- state UNKNOWN." every 5 s, and the node freezing: with
    no recorder running, the watchdog used to block the node's only
    executor thread for 2 s on every tick and log the same ERROR forever.
    """

    def _control(self, owns_launch_process):
        node = FakeNode()
        control = RosbagControl(node, '/tmp/bags', start_mode='task', owns_launch_process=owns_launch_process)
        for client in node.clients.values():
            client.service_available = False
        return node, control

    def _messages(self, node, level):
        return [c.args[0] for c in getattr(node.logger, level).call_args_list]

    def test_first_check_is_deferred_so_a_running_recorder_has_time_to_be_discovered(self):
        node, control = self._control(owns_launch_process=False)
        assert control.state == UNKNOWN
        assert [t[0] for t in node.timers].count(FIRST_CHECK_DELAY_SEC) == 1

    def test_missing_recorder_is_reported_once_not_every_watchdog_tick(self):
        node, control = self._control(owns_launch_process=False)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)
        for _ in range(10):
            control.watchdog_cb()
        infos = [m for m in self._messages(node, 'info') if 'No rosbag2 recorder is running' in m]
        assert len(infos) == 1
        # Not an error when this launch never started a recorder itself.
        assert not [m for m in self._messages(node, 'error') if 'recorder' in m.lower()]

    def test_missing_recorder_is_one_error_when_this_launch_owns_it(self):
        node, control = self._control(owns_launch_process=True)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)
        for _ in range(10):
            control.watchdog_cb()
        errors = [m for m in self._messages(node, 'error') if 'unreachable' in m]
        assert len(errors) == 1

    def test_recorder_coming_back_is_reported_once(self):
        node, control = self._control(owns_launch_process=False)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)
        control.is_discovery_client.service_available = True
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.watchdog_cb()
        assert control.state == CLOSED
        assert [m for m in self._messages(node, 'info') if 'reachable again' in m] == ['rosbag2 recorder reachable again.']

    def test_start_without_a_recorder_is_remembered_and_fires_when_one_appears(self):
        node, control = self._control(owns_launch_process=False)
        node.fire_timers(FIRST_CHECK_DELAY_SEC)
        control.handle_start()
        assert control.record_client.calls == []  # nothing to talk to yet, and no recursion

        for client in node.clients.values():
            client.service_available = True
        control.is_discovery_client.queue_response(_discovery_response(False))
        control.record_client.queue_response(FakeFuture(result=MagicMock(return_code=0, error_string='')))
        control.watchdog_cb()          # recorder discovered -> start scheduled
        node.fire_timers(0.1)
        assert len(control.record_client.calls) == 1

    def test_a_call_to_a_missing_service_retries_on_a_timer_instead_of_waiting(self):
        node, control = self._control(owns_launch_process=False)
        control.state = PAUSED
        control.handle_start()  # PAUSED -> resume, but the service isn't up
        retry_timers = [t for t in node.timers if t[0] == SERVICE_WAIT_SEC]
        assert len(retry_timers) == 1
        assert control.resume_client.calls == []


class TestIsAnyRosbagProcessRunning:
    """Independent of RosbagControl's own /rosbag2_recorder service-based
    state machine -- a plain process-table scan, so a `ros2 bag record`
    launched with a custom --node-name (the one case service-name-based
    detection genuinely can't identify) still shows up as "something is
    recording" at all, honestly. Real subprocesses, not mocked psutil --
    matches this repo's own "real execution over mocking" convention.
    """

    def test_detects_a_real_process_whose_cmdline_looks_like_a_bag_recording(self):
        import subprocess
        import time
        proc = subprocess.Popen([
            "python3", "-c", "import time; time.sleep(5)",
            "ros2", "bag", "record",  # trailing argv, ignored by the script, visible in its cmdline
        ])
        try:
            for _ in range(20):
                if is_any_rosbag_process_running():
                    break
                time.sleep(0.1)
            assert is_any_rosbag_process_running() is True
        finally:
            proc.terminate()
            proc.wait(timeout=5)

    def test_returns_false_once_the_process_is_gone(self):
        import subprocess
        proc = subprocess.Popen(["python3", "-c", "import time; time.sleep(0.01)", "ros2", "bag", "record"])
        proc.wait(timeout=5)
        assert is_any_rosbag_process_running() is False

    def test_an_unrelated_process_is_not_a_false_positive(self):
        import subprocess
        import time
        proc = subprocess.Popen(["python3", "-c", "import time; time.sleep(5)"])
        try:
            time.sleep(0.2)
            assert is_any_rosbag_process_running() is False
        finally:
            proc.terminate()
            proc.wait(timeout=5)
