"""The World's action nodes on a robot (NV2, audit I7-5): none of them reports a success it didn't have.

All seven used to wait 0.3 s and return SUCCESS. Now six FAIL with "not available on this robot yet", and
NavigateTo returns what Nav2 returns. The rows go through handle_run_task, so they read what the dashboard's
task report says. The last class talks to a real action server (rclpy, nav2_msgs) in a namespace of its own, so
it can never reach a robot's real Nav2.
"""
import os
import subprocess
import sys
import threading
import time
import types
from unittest import mock

import pytest
from py_trees import common

from xparo.bt_engine.executor import BehaviorTreeExecutor
from xparo.bt_engine.nodes import navigate_to
from xparo.bt_engine.run_task import handle_run_task

STUBS = {
    "PlayAudio": '<PlayAudio file_path="/x.mp3"/>',
    "DockRobot": '<DockRobot dock_method="docking"/>',
    "CheckBatteryLevel": '<CheckBatteryLevel min_level="20"/>',
    "SpeakText": '<SpeakText text="hello"/>',
    "NotifyPatient": '<NotifyPatient tray="A"/>',
    "LoadNextDelivery": '<LoadNextDelivery/>',
}


class Engine:
    def add_live_update(self, data):
        pass


def run(xml, node=None, blackboard=None, during=None, **val):
    """The TASK_RESULT of one task; during(cancel) runs beside it."""
    out = []
    val = {"task_id": "t", "run_id": "r", "tree_xml": xml, "blackboard": blackboard or {}, "stage": "development", **val}
    thread = threading.Thread(target=handle_run_task, args=(BehaviorTreeExecutor(node, Engine()), val, out.append),
                              kwargs={"xparo_stage": "development"}, daemon=True)
    thread.start()
    if during is not None:
        during()
    thread.join(30)
    assert out, "the task never ended"
    return out[0]["TASK_RESULT"]


class TestNodesWithNothingBehindThem:
    @pytest.mark.parametrize("tag", sorted(STUBS))
    def test_fails_and_the_report_says_why(self, tag):
        result = run(STUBS[tag])
        assert result["success"] is False and result["outcome"] == "failed"
        assert result["failed_node"]["tag"] == tag
        assert f"{tag} is not available on this robot yet" in result["explanation"]

    def test_a_missing_input_is_still_named_first(self):
        result = run('<SpeakText text="{never_set}"/>')
        assert "'text' is required" in result["explanation"]

    def test_no_retry_is_asked_for_what_can_only_fail_again(self):
        assert run('<Sequence><AlwaysSuccess/><SpeakText text="hello"/></Sequence>')["retryable"] is False
        assert run('<Sequence><AlwaysSuccess/><AlwaysFailure/></Sequence>')["retryable"] is True
        assert run('<Fallback><AlwaysFailure/><SpeakText text="sorry"/></Fallback>')["retryable"] is True      # the other way may work next time

    def test_a_fallback_can_take_another_way(self):
        assert run(f'<Fallback>{STUBS["SpeakText"]}<AlwaysSuccess/></Fallback>')["success"] is True

    def test_a_trees_flow_can_be_tried_without_the_node(self):
        """As the docs say it: _successIf="true" on the node."""
        for xml in (*STUBS.values(), '<NavigateTo location="{never_set}"/>'):
            assert run(xml.replace("/>", ' _successIf="true"/>'))["success"] is True, xml


class TestPlaces:
    @pytest.mark.parametrize("text,place", [
        ("xy:3.5,-1.2", (3.5, -1.2, 0.0)), ("XY: 3 , 4 , 90", (3.0, 4.0, 1.5707963)), (" xy:-1,0,-180 ", (-1.0, 0.0, -3.1415927)),
    ])
    def test_reads_the_worlds_xy_form(self, text, place):
        assert navigate_to.parse_place(text) == pytest.approx(place)

    @pytest.mark.parametrize("text", ["Example A", "kitchen", "geo:19.0,72.8", "3,4", "xy:3", "xy:a,b", ""])
    def test_anything_else_is_not_a_place(self, text):
        assert navigate_to.parse_place(text) is None

    def test_a_place_name_fails_and_says_what_to_write(self):
        why = run('<NavigateTo location="Example A"/>', node=FakeNode(FakeClient()))["explanation"]
        assert "doesn't know the place 'Example A'" in why and "xy:x,y,yaw" in why


# ---- NavigateTo against a scripted action client: every way a goal can end

class Future:
    def __init__(self):
        self.value, self.callbacks = None, []

    def done(self):
        return self.value is not None

    def result(self):
        return self.value

    def add_done_callback(self, callback):
        self.callbacks.append(callback)
        if self.done():
            callback(self)

    def set(self, value):
        self.value = value
        for callback in self.callbacks:
            callback(self)


class Handle:
    def __init__(self, accepted=True):
        self.accepted, self.ended, self.cancels = accepted, Future(), 0

    def get_result_async(self):
        return self.ended

    def cancel_goal_async(self):
        self.cancels += 1


class FakeClient:
    def __init__(self, ready=True):
        self.ready, self.goals, self.answer, self.feedback = ready, [], Future(), None

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal, feedback_callback=None):
        self.goals.append(goal)
        self.feedback = feedback_callback
        return self.answer


class FakeNode:
    def __init__(self, client):
        self._xparo_nav2_client = client

    def get_namespace(self):
        return "/"


def ended(status, **result):
    return types.SimpleNamespace(status=status, result=types.SimpleNamespace(**result))


GO = '<NavigateTo location="xy:3,4,90"/>'


class TestNavigateTo:
    @pytest.fixture(autouse=True)
    def ros(self, monkeypatch):
        pytest.importorskip("rclpy")
        pytest.importorskip("nav2_msgs.action")
        monkeypatch.setattr(navigate_to, "SERVER_WAIT_S", 0.3)
        monkeypatch.setattr(navigate_to, "ANSWER_WAIT_S", 0.5)
        monkeypatch.setattr(navigate_to, "GONE_S", 0.3)

    def go(self, client, xml=GO, during=None, **val):
        return run(xml, node=FakeNode(client), during=during, **val)

    def accepted(self, status=None, **result):
        client, handle = FakeClient(), Handle()
        client.answer.set(handle)
        if status is not None:
            handle.ended.set(ended(status, **result))
        return client, handle

    def test_nav2_arrived(self):
        client, _ = self.accepted(4)
        assert self.go(client)["success"] is True
        pose = client.goals[0].pose
        assert pose.header.frame_id == "map" and (pose.header.stamp.sec, pose.header.stamp.nanosec) == (0, 0)
        assert (pose.pose.position.x, pose.pose.position.y) == (3.0, 4.0)
        assert (pose.pose.orientation.z, pose.pose.orientation.w) == pytest.approx((0.70710678, 0.70710678))

    def test_nav2_gave_up_with_its_error_named(self):
        client, _ = self.accepted(6, error_code=204, error_msg="")
        why = self.go(client)["explanation"]
        assert "Nav2 gave up on the goal xy:3,4,90 (error 204" in why

    def test_nav2_gave_up_without_a_code_as_on_humble(self):
        client, _ = self.accepted(6)
        why = self.go(client)["explanation"]
        assert "Nav2 gave up on the goal xy:3,4,90 (Nav2's own log says why; a newer goal also ends this one)" in why

    def test_cancelled_inside_nav2(self):
        client, _ = self.accepted(5)
        assert "was cancelled in Nav2" in self.go(client)["explanation"]

    def test_refused(self):
        client = FakeClient()
        client.answer.set(Handle(accepted=False))
        assert "Nav2 refused the goal" in self.go(client)["explanation"]

    def test_no_nav2_running(self):
        client = FakeClient(ready=False)
        result = self.go(client)
        assert result["success"] is False and client.goals == []
        assert "Nav2 isn't running on this robot (no /navigate_to_pose action" in result["explanation"]

    def test_nav2_stops_while_it_drives(self):
        client, handle = self.accepted()

        def stop():
            time.sleep(0.4)
            client.ready = False
        assert "Nav2 stopped while it was driving" in self.go(client, during=stop)["explanation"]
        assert handle.cancels == 1             # only out of reach (another computer, a network gap): it must not drive on

    def test_a_nav2_that_falls_silent_fails_the_task_and_is_told_to_stop(self, monkeypatch):
        monkeypatch.setattr(navigate_to, "SILENT_S", 0.6, raising=False)
        client, handle = self.accepted()

        def talk():
            for _ in range(10):
                time.sleep(0.1)
                client.feedback(types.SimpleNamespace(feedback=types.SimpleNamespace(distance_remaining=2.0, number_of_recoveries=0)))
        started = time.monotonic()
        result = self.go(client, during=talk, timeout_s=5)
        assert result["outcome"] == "failed" and "no word from Nav2 for 0.6 s while it was driving to xy:3,4,90" in result["explanation"]
        assert handle.cancels == 1 and time.monotonic() - started > 1.4      # not while it talked

    def test_an_answer_that_comes_too_late_never_drives_the_robot(self):
        client, late = FakeClient(), Handle()
        assert "didn't answer the goal" in self.go(client)["explanation"]
        client.answer.set(late)
        assert late.cancels == 1

    def test_the_time_limit_cancels_the_goal(self):
        client, handle = self.accepted()
        assert self.go(client, timeout_s=0.5)["outcome"] == "timeout"
        assert handle.cancels == 1

    def test_no_goal_is_cancelled_after_it_ended(self):
        client, handle = self.accepted(4)
        self.go(client)
        assert handle.cancels == 0

    def test_nav2_not_installed(self, monkeypatch):
        def missing():
            raise ImportError("No module named 'nav2_msgs'")
        monkeypatch.setattr(navigate_to, "_action_type", missing)
        node = types.SimpleNamespace(get_namespace=lambda: "/")
        assert "Nav2 isn't installed on this robot" in run(GO, node=node)["explanation"]


def test_without_a_ros_node_it_fails():
    """xparo-robot (no ROS 2) and trees ticked offline: nothing drives, so nothing arrived."""
    result = run(GO)
    assert result["success"] is False and "without its ROS 2 node" in result["explanation"]


# ---- and against a real NavigateToPose server

@pytest.fixture
def nav2():
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("nav2_msgs.action")
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor

    context = rclpy.context.Context()
    rclpy.init(context=context)
    ns = f"/xparo_test_{os.getpid()}"
    robot = rclpy.create_node("xparo", namespace=ns, context=context)
    server_node = rclpy.create_node("bt_navigator", namespace=ns, context=context)
    state = types.SimpleNamespace(end="succeed", accept=True, goals=[], cancelled=0, robot=robot, hold=0.3,
                                  events=[], stops_in=0.0)

    def execute(goal):
        state.goals.append(goal.request.pose)
        state.events.append(("starts", goal.request.pose.pose.position.x))
        until = time.monotonic() + state.hold
        while time.monotonic() < until:
            if goal.is_cancel_requested:
                state.cancelled += 1
                time.sleep(state.stops_in)
                state.events.append(("ended", goal.request.pose.pose.position.x))
                goal.canceled()
                return NavigateToPose.Result()
            goal.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.5))
            time.sleep(0.05)
        result = NavigateToPose.Result()
        if state.end == "abort":
            if hasattr(result, "error_code"):
                result.error_code = 204
            goal.abort()
        else:
            goal.succeed()
        return result

    server = ActionServer(server_node, NavigateToPose, "navigate_to_pose", execute,
                          callback_group=ReentrantCallbackGroup(),
                          goal_callback=lambda _: GoalResponse.ACCEPT if state.accept else GoalResponse.REJECT,
                          cancel_callback=lambda _: CancelResponse.ACCEPT)
    # the robot's node spins alone in one thread, as rclpy.spin(xparo) does
    executors = [SingleThreadedExecutor(context=context), MultiThreadedExecutor(4, context=context)]
    executors[0].add_node(robot)
    executors[1].add_node(server_node)
    threads = [threading.Thread(target=e.spin, daemon=True) for e in executors]
    for thread in threads:
        thread.start()
    yield state
    for e in executors:
        e.shutdown()
    for thread in threads:
        thread.join(5)
    server.destroy()
    rclpy.shutdown(context=context)


class TestNavigateToWithARealActionServer:
    def test_drives_to_the_place_and_returns_nav2s_success(self, nav2):
        result = run(GO, node=nav2.robot)
        assert result["success"] is True, result
        assert result["duration_s"] >= nav2.hold
        assert (nav2.goals[0].pose.position.x, nav2.goals[0].pose.position.y) == (3.0, 4.0)

    def test_nav2s_abort_fails_the_task(self, nav2):
        nav2.end = "abort"
        why = run(GO, node=nav2.robot)["explanation"]
        assert "Nav2 gave up on the goal xy:3,4,90" in why
        from nav2_msgs.action import NavigateToPose
        if hasattr(NavigateToPose.Result(), "error_code"):    # not on Humble
            assert "error 204 GOAL_OUTSIDE_MAP" in why

    def test_a_refused_goal_fails_the_task(self, nav2):
        nav2.accept = False
        assert "Nav2 refused the goal" in run(GO, node=nav2.robot)["explanation"]

    def test_the_time_limit_stops_nav2(self, nav2):
        nav2.hold = 20
        assert run(GO, node=nav2.robot, timeout_s=1)["outcome"] == "timeout"
        deadline = time.monotonic() + 5
        while not nav2.cancelled and time.monotonic() < deadline:
            time.sleep(0.05)
        assert nav2.cancelled == 1

    def test_the_next_goal_waits_until_nav2_has_stopped_the_one_before(self, nav2):
        """A reactive tree halts one NavigateTo and starts another in the same tick. Nav2 ends a goal that comes while it
        still stops the one before together with that one (nav2_util's SimpleActionServer.terminate_all)."""
        nav2.hold, nav2.stops_in = 5, 0.5
        first, second = (navigate_to.NavigateToNode("go", {"location": f"xy:{x},0"}, {}, ros_node=nav2.robot) for x in (3, 9))

        def tick(node, until, seconds=10):
            deadline = time.monotonic() + seconds
            while not until() and time.monotonic() < deadline:
                node.tick_once()
                time.sleep(0.02)
            assert until(), (node.feedback_message, nav2.events)
        tick(first, lambda: nav2.events and "left" in first.feedback_message)
        nav2.hold = 0.3
        first.stop(common.Status.INVALID)
        second.tick_once()
        tick(second, lambda: second.status != common.Status.RUNNING)
        assert second.status == common.Status.SUCCESS
        assert nav2.events == [("starts", 3.0), ("ended", 3.0), ("starts", 9.0)]

    def test_a_patrol_uses_one_client(self, nav2):
        patrol = "<Sequence>" + "".join(f'<NavigateTo location="xy:{n},0"/>' for n in range(3)) + "</Sequence>"
        assert run(patrol, node=nav2.robot)["success"] is True
        client = nav2.robot._xparo_nav2_client
        assert run(patrol, node=nav2.robot)["success"] is True
        assert nav2.robot._xparo_nav2_client is client
        assert [w for w in nav2.robot.waitables if type(w) is type(client)] == [client]
        assert [g.pose.position.x for g in nav2.goals] == [0, 1, 2, 0, 1, 2]


# A Nav2 of its own process: kill -9 is how a crash looks from outside. It waits for a line before it offers its action.
A_NAV2 = """
import sys, time, rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer
rclpy.init(); node = rclpy.create_node('bt_navigator', namespace=sys.argv[1])
def drive(goal):
    print('goal', flush=True)
    while True: goal.publish_feedback(NavigateToPose.Feedback(distance_remaining=9.0)); time.sleep(0.1)
print('waits', flush=True); sys.stdin.readline()
server = ActionServer(node, NavigateToPose, 'navigate_to_pose', drive); print('ready', flush=True); rclpy.spin(node)
"""


def test_a_nav2_that_dies_and_starts_again_does_not_leave_the_task_hanging():
    """With respawn or systemd a new Nav2 is there in a few seconds. It has no goal, so the robot stands: the task has to say so."""
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("nav2_msgs.action")
    from rclpy.executors import SingleThreadedExecutor
    context = rclpy.context.Context()
    rclpy.init(context=context)
    ns = f"/xparo_dies_{os.getpid()}"
    robot = rclpy.create_node("xparo", namespace=ns, context=context)
    spin = SingleThreadedExecutor(context=context)
    spin.add_node(robot)
    thread = threading.Thread(target=spin.spin, daemon=True)
    thread.start()
    nav2s = [subprocess.Popen([sys.executable, "-c", A_NAV2, ns], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) for _ in range(2)]

    def says(nav2, word):
        assert nav2.stdout.readline() == word + "\n"

    def begins(nav2):
        nav2.stdin.write("\n")
        nav2.stdin.flush()
        says(nav2, "ready")

    def dies_and_comes_back():
        says(nav2s[0], "goal")
        time.sleep(1)
        nav2s[0].kill()
        time.sleep(2)
        begins(nav2s[1])
    try:
        for nav2 in nav2s:
            says(nav2, "waits")
        begins(nav2s[0])
        result = run(GO, node=robot, during=dies_and_comes_back, timeout_s=25)
        assert result["outcome"] == "failed", result["explanation"]
        assert "no word from Nav2 for 10 s while it was driving to xy:3,4,90 (did it start again?)" in result["explanation"]
    finally:
        for nav2 in nav2s:
            nav2.kill()
            nav2.wait()
        spin.shutdown()
        thread.join(5)
        rclpy.shutdown(context=context)
    assert "goal" not in nav2s[1].stdout.read()      # and the new one was not sent a second drive


def test_what_nav2s_tree_does_is_passed_on_also_on_humble(tmp_path):
    """Humble's BehaviorTreeStatusChange has no uid: every step of Nav2's tree was an ERROR of the xparo node, and a problem on the dashboard."""
    pytest.importorskip("rclpy")
    with mock.patch("ament_index_python.packages.get_package_share_directory", return_value=str(tmp_path)):     # as test_node_lifecycle.py
        from xparo.xparo_ros import Xparo
    event = types.SimpleNamespace(timestamp=types.SimpleNamespace(sec=5, nanosec=0), node_name="FollowPath", previous_status="IDLE", current_status="RUNNING")
    sent, errors = [], []
    node = types.SimpleNamespace(xparo_engine=types.SimpleNamespace(add_live_update=sent.append), get_logger=lambda: types.SimpleNamespace(error=errors.append))
    Xparo.navigation_callback(node, types.SimpleNamespace(event_log=[event]))
    assert errors == [] and [(e["node_name"], e["curr"]) for e in sent] == [("FollowPath", "RUNNING")]
