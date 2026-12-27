"""xparo/go_ahead.py: "ros2 run xparo go_ahead 2" gives Nav2 a goal in the map, counted once from the robot. A goal in the
robot's own frame never ends on Humble: Nav2 counts it from the robot again each time it plans (tester round 3, 27 Dec 2026)."""
import math
import pathlib
import sys
import time
import types

import pytest

from xparo import go_ahead

PACKAGE = pathlib.Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('yaw, ahead, left, place', [
    (0.0, 2, 0, (122.0, -45.0)), (math.pi / 2, 2, 0, (120.0, -43.0)), (math.pi, 2, 0, (118.0, -45.0)),
    (0.0, 8, 3, (128.0, -42.0)), (math.pi / 2, 8, 3, (117.0, -37.0)), (0.0, -1, -2, (119.0, -47.0))])
def test_the_place_is_counted_from_where_the_robot_stands_and_looks(yaw, ahead, left, place):
    assert go_ahead.place_ahead(120.0, -45.0, yaw, ahead, left) == pytest.approx(place)


def test_the_yaw_of_a_robot():
    for yaw in (-3.0, -1.2, 0.0, 0.7, 3.1):
        q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        assert go_ahead.yaw_of(q) == pytest.approx(yaw)


def test_the_metres_may_be_negative_and_must_be_numbers():
    assert vars(go_ahead.read_args(['2'])) == {'ahead': 2.0, 'left': 0.0, 'map': 'map', 'robot': 'base_link'}
    args = go_ahead.read_args(['-1.5', '-3'])
    assert (args.ahead, args.left) == (-1.5, -3.0)
    for wrong in ([], ['two'], ['nan'], ['2', 'inf']):
        with pytest.raises(SystemExit):
            go_ahead.read_args(wrong)


class Nav2:
    """Stands in for Nav2 and SLAM: `lost` goals get no answer, then the robot drives there in some turns."""

    def __init__(self, monkeypatch, lost=0, accepted=True, status=4, there=True, interrupt=False):
        self.goals, self.cancelled, self.turns, self.at = [], 0, 0, [120.0, -45.0, math.pi / 2]
        world, clock = self, [100.0]

        class Future:
            def __init__(self, value=None, turns=0):
                self.value, self.until = value, world.turns + turns

            def done(self):
                return self.value is not None and world.turns >= self.until

            def result(self):
                return self.value

        class Handle:
            def __init__(self):
                self.accepted = accepted

            def get_result_async(self):
                pose = world.goals[-1].pose.pose.position
                world.drive_to = (pose.x, pose.y)
                return Future(types.SimpleNamespace(status=status, result=types.SimpleNamespace(error_code=0)), 20)

            def cancel_goal_async(self):
                world.cancelled += 1
                return Future(True)

        class Client:
            def __init__(self, node, kind, name):
                assert name == 'navigate_to_pose'

            def server_is_ready(self):
                return there

            def send_goal_async(self, goal, feedback_callback=None):
                world.goals.append(goal)
                return Future(Handle() if len(world.goals) > lost else None)

        class Buffer:
            def lookup_transform(self, target, source, when):
                assert (target, source) == ('map', 'base_link')
                x, y, yaw = world.at
                q = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
                return types.SimpleNamespace(transform=types.SimpleNamespace(
                    translation=types.SimpleNamespace(x=x, y=y, z=0.0), rotation=q))

        def spin_once(node, timeout_sec):
            world.turns += 1
            clock[0] += timeout_sec
            if interrupt and world.turns > 5:
                raise KeyboardInterrupt
            if hasattr(world, 'drive_to'):
                world.at[:2] = world.drive_to

        class Goal:
            def __init__(self):
                xyz = types.SimpleNamespace
                self.pose = xyz(header=xyz(frame_id=''), pose=xyz(position=xyz(x=0.0, y=0.0), orientation=xyz(z=0.0, w=1.0)))

        def module(name, **names):
            m = types.ModuleType(name)
            m.__dict__.update(names)
            monkeypatch.setitem(sys.modules, name, m)
        module('rclpy', spin_once=spin_once)
        module('rclpy.action', ActionClient=Client)
        module('rclpy.time', Time=object)
        module('nav2_msgs')
        module('nav2_msgs.action', NavigateToPose=types.SimpleNamespace(Goal=Goal))
        module('tf2_ros', Buffer=Buffer, TransformListener=lambda buffer, node: None, TransformException=KeyError)
        monkeypatch.setattr(time, 'monotonic', lambda: clock[0])

    def run(self, *metres):
        said = []
        return go_ahead.drive(None, go_ahead.read_args([str(m) for m in metres]), said.append), said


def test_the_goal_is_given_in_the_map_and_once(monkeypatch):
    nav2 = Nav2(monkeypatch)
    code, said = nav2.run(2)
    assert code == 0 and len(nav2.goals) == 1
    pose = nav2.goals[0].pose
    assert pose.header.frame_id == 'map'                      # not base_link: on Humble that goal never ends
    assert (pose.pose.position.x, pose.pose.position.y) == pytest.approx((120.0, -43.0))
    assert go_ahead.yaw_of(types.SimpleNamespace(x=0, y=0, z=pose.pose.orientation.z, w=pose.pose.orientation.w)) == pytest.approx(math.pi / 2)
    assert said[0] == 'The robot is at x 120.00, y -45.00 of map. Goal: x 120.00, y -43.00.'
    assert said[-1].startswith('Arrived, 0.00 m from the place')


def test_a_goal_without_an_answer_is_sent_again(monkeypatch):
    nav2 = Nav2(monkeypatch, lost=1)
    code, said = nav2.run(2)
    assert code == 0 and len(nav2.goals) == 2 and nav2.goals[0] is nav2.goals[1]
    assert 'Nav2 did not answer: sending the goal again.' in said
    nav2 = Nav2(monkeypatch, lost=9)
    assert nav2.run(2)[0] == 1 and len(nav2.goals) == 3


def test_it_says_what_is_missing(monkeypatch):
    code, said = Nav2(monkeypatch, there=False).run(2)
    assert code == 1 and 'Managed nodes are active' in said[-1]
    code, said = Nav2(monkeypatch, accepted=False).run(2)
    assert code == 1 and 'refused' in said[-1]
    code, said = Nav2(monkeypatch, status=6).run(2)
    assert code == 1 and said[-1].startswith('Nav2 gave up')


def test_ctrl_c_takes_the_goal_back(monkeypatch):
    nav2 = Nav2(monkeypatch, interrupt=True)
    code, said = nav2.run(2)
    assert code == 130 and nav2.cancelled == 1 and said[-1] == 'The goal was taken back.'


def test_it_is_installed_as_a_command():
    cmake = ' '.join((PACKAGE / 'CMakeLists.txt').read_text().split())
    assert 'install(PROGRAMS ${PROJECT_NAME}/go_ahead.py DESTINATION lib/${PROJECT_NAME} RENAME go_ahead )' in cmake
    assert (PACKAGE / 'xparo/go_ahead.py').read_text().startswith('#!/usr/bin/env python3\n')
