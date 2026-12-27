"""NavigateTo: drives the robot to a place with Nav2.

On a robot it sends one goal to Nav2's navigate_to_pose action
(nav2_msgs/action/NavigateToPose) and returns what Nav2 returns: SUCCESS when
Nav2 says the robot arrived; FAILURE, with the reason in the task report, when
Nav2 refuses, aborts or cancels the goal, stops or falls silent while it
drives, or doesn't run here at all. Halting the node (task cancelled, time limit, a parent that
moves on) cancels the goal. Stopping the xparo node itself doesn't: Nav2 then
finishes the goal it has. A tree that halts one NavigateTo and starts another
in the same tick gets the next goal out once Nav2 has ended the first.

location: "xy:x,y" or "xy:x,y,yaw", metres in Nav2's map frame and degrees
(yaw 0 when left out), the same form XPARO World takes. World's place names
and "geo:lat,lon" are not known on a robot: the node fails and says so.

Nav2 stays optional: nav2_msgs is imported when the node first runs. Calls to
the action client come from the task's thread while the node spins in another,
as ParamSet's do (newer rclpy releases of Humble and Jazzy lock around them);
everything else is polled from update(), so nothing here can raise inside the spin.
"""
import math
import re
import threading
import time

import py_trees
from py_trees import common

from .base import BlackboardKeyError, resolve_attrs

ACTION = "navigate_to_pose"
SERVER_WAIT_S = 5.0    # for Nav2's action server to show up in the ROS graph
ANSWER_WAIT_S = 10.0   # for Nav2 to accept or refuse the goal
STOP_WAIT_S = 5.0      # for Nav2 to end a cancelled goal: one sent before that can be ended together with it
GONE_S = 5.0           # Nav2's action server out of the graph this long while it drives: it stopped
SILENT_S = 10.0        # no feedback this long (it comes many times a second): a Nav2 that was restarted has no goal

OTHER_REASON = "Nav2's own log says why; a newer goal also ends this one"

_NUMBER = r"(-?\d+(?:\.\d+)?)"
_XY_RE = re.compile(rf"^xy:\s*{_NUMBER}\s*,\s*{_NUMBER}(?:\s*,\s*{_NUMBER})?$", re.IGNORECASE)

_client_lock = threading.Lock()


def parse_place(location):
    """(x, y, yaw in radians) for "xy:x,y[,yaw_deg]", else None."""
    match = _XY_RE.match(str(location).strip())
    if match is None:
        return None
    x, y, yaw = match.groups()
    return float(x), float(y), math.radians(float(yaw or 0.0))


def _action_type():
    from nav2_msgs.action import NavigateToPose
    return NavigateToPose


def _action_client(ros_node):
    """One client per ROS node, kept on it: a client made for every run would
    stay in the node's wait set for good."""
    from rclpy.action import ActionClient
    with _client_lock:
        client = getattr(ros_node, "_xparo_nav2_client", None)
        if client is None:
            client = ros_node._xparo_nav2_client = ActionClient(ros_node, _action_type(), ACTION)
        return client


def _error_text(result):
    """Nav2's own words for an aborted goal: its error code with the name the
    installed nav2_msgs gives it (Humble's result carries no code), and its
    error_msg where there is one (Kilted and later)."""
    code = getattr(result, "error_code", 0)
    parts = []
    if code:
        name = ""
        try:
            from nav2_msgs import action
            for kind in ("ComputePathToPose", "FollowPath"):
                constants = type(getattr(action, kind).Result)
                name = name or next((n for n in dir(constants)
                                     if n.isupper() and getattr(getattr(action, kind).Result, n) == code), "")
        except (ImportError, AttributeError):
            pass
        parts.append(f"error {code}" + (f" {name}" if name else ""))
    message = str(getattr(result, "error_msg", "") or "").strip()
    if message:
        parts.append(message)
    return ": ".join(parts)


class _Goal:
    """One goal on its way through Nav2, polled by the node."""

    def __init__(self, client, place):
        from geometry_msgs.msg import PoseStamped
        x, y, yaw = place
        pose = PoseStamped()
        pose.header.frame_id = "map"      # stamp 0: the newest transform
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal = _action_type().Goal()
        goal.pose = pose
        self.client = client
        self.feedback = None
        self.handle = None
        self.result = None
        self.sent_at = self.seen_at = self.heard_at = time.monotonic()
        self.cancelled_at = None
        self.answer = client.send_goal_async(goal, feedback_callback=self._on_feedback)

    def _on_feedback(self, message):
        self.feedback, self.heard_at = message.feedback, time.monotonic()

    def cancel(self):
        """Stops the robot, also when Nav2 hasn't answered the goal yet."""
        self.cancelled_at = time.monotonic()
        if self.handle is not None:
            self.handle.cancel_goal_async()
        else:
            self.answer.add_done_callback(self._cancel_once_accepted)

    def stopping(self):
        """Cancelled, and Nav2 hasn't ended it yet."""
        if self.cancelled_at is None or time.monotonic() - self.cancelled_at > STOP_WAIT_S:
            return False
        if self.handle is None:
            if not self.answer.done():
                return True
            handle = self.answer.result()
            if not handle.accepted:
                return False
            self.handle, self.result = handle, handle.get_result_async()
        return not self.result.done()

    @staticmethod
    def _cancel_once_accepted(answer):
        try:
            handle = answer.result()
            if handle.accepted:
                handle.cancel_goal_async()
        except Exception as e:  # noqa: BLE001 -- runs in the node's spin, where a raise would end the node
            print(f"[bt_engine] NavigateTo: couldn't cancel the goal: {e}")


class NavigateToNode(py_trees.behaviour.Behaviour):
    TAG = "NavigateTo"
    REQUIRED_ATTRS = ("location",)

    def __init__(self, name, attrs, blackboard, ros_node=None):
        super().__init__(name=name)
        self.attrs = attrs
        self.blackboard = blackboard
        self.ros_node = ros_node
        self._goal = None
        self._where = ""
        self._waiting_since = None

    def initialise(self):
        self._goal = None
        self._waiting_since = None

    def terminate(self, new_status):
        goal, self._goal = self._goal, None
        if goal is not None and new_status == common.Status.INVALID:
            try:
                goal.cancel()
            except Exception as e:  # noqa: BLE001 -- halting must go on
                print(f"[bt_engine] NavigateTo: couldn't cancel the goal: {e}")

    def _fail(self, reason):
        self.feedback_message = reason
        return common.Status.FAILURE

    def _running(self, note):
        self.feedback_message = note
        return common.Status.RUNNING

    def update(self):
        return self._start() if self._goal is None else self._follow(self._goal)

    def _start(self):
        try:
            location = resolve_attrs(self.attrs, self.blackboard, required=self.REQUIRED_ATTRS)["location"]
        except BlackboardKeyError as e:
            return self._fail(str(e))
        place = parse_place(location)
        if place is None:
            return self._fail(f"this robot doesn't know the place {str(location)[:64]!r}. Give it as xy:x,y,yaw "
                              f"(metres in Nav2's map frame, degrees), for example xy:3.5,-1.2,90")
        if self.ros_node is None:
            return self._fail("NavigateTo drives with Nav2, and this XPARO runs without its ROS 2 node")
        try:
            client = _action_client(self.ros_node)
        except ImportError:
            return self._fail("NavigateTo drives with Nav2, and Nav2 isn't installed on this robot (no nav2_msgs)")
        now = time.monotonic()
        if not client.server_is_ready():
            if self._waiting_since is None:
                self._waiting_since = now
            if now - self._waiting_since < SERVER_WAIT_S:
                return self._running("looking for Nav2")
            action = f"{self.ros_node.get_namespace().rstrip('/')}/{ACTION}"
            return self._fail(f"Nav2 isn't running on this robot (no {action} action after {SERVER_WAIT_S:g} s). "
                              f"Start Nav2, then run the task again")
        before = getattr(client, "_xparo_goal", None)
        if before is not None and before.stopping():
            return self._running("waiting until Nav2 has stopped the goal before")
        self._where = str(location).strip()
        self._goal = client._xparo_goal = _Goal(client, place)
        return self._running(f"goal {self._where} sent to Nav2")

    def _follow(self, goal):
        from action_msgs.msg import GoalStatus
        now = time.monotonic()
        if goal.client.server_is_ready():
            goal.seen_at = now
        gone = now - goal.seen_at > GONE_S

        if goal.handle is None:
            if goal.answer.done():
                handle = goal.answer.result()
                if not handle.accepted:
                    return self._fail(f"Nav2 refused the goal {self._where} (is Nav2 active?)")
                goal.handle, goal.result, goal.heard_at = handle, handle.get_result_async(), now
            elif gone or now - goal.sent_at > ANSWER_WAIT_S:
                goal.cancel()     # an answer that still comes must not drive the robot
                return self._fail(f"Nav2 didn't answer the goal {self._where}")
            return self._running(f"goal {self._where} sent to Nav2")

        if goal.result.done():
            answer = goal.result.result()
            if answer.status == GoalStatus.STATUS_SUCCEEDED:
                self.feedback_message = f"Nav2 arrived at {self._where}"
                return common.Status.SUCCESS
            if answer.status == GoalStatus.STATUS_CANCELED:
                return self._fail(f"the goal {self._where} was cancelled in Nav2")
            why = _error_text(answer.result)
            return self._fail(f"Nav2 gave up on the goal {self._where}" + f" ({why or OTHER_REASON})")
        if gone or now - goal.heard_at > SILENT_S:
            goal.cancel()     # a Nav2 that is only out of reach must not drive on
            return self._fail(f"Nav2 stopped while it was driving to {self._where}" if gone else
                              f"no word from Nav2 for {SILENT_S:g} s while it was driving to {self._where} (did it start again?)")
        note = f"Nav2 drives to {self._where}"
        if goal.feedback is not None:
            note += f": {goal.feedback.distance_remaining:.1f} m left"
            if goal.feedback.number_of_recoveries:
                note += f", {goal.feedback.number_of_recoveries} recoveries"
        return self._running(note)
