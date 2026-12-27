"""DockRobot: in XPARO World the robot drives to a placed dock.

On a robot it FAILS with "not available on this robot yet": nothing here talks
to a docking server.
# TODO(hardware): Nav2's docking server; dock_method is "docking" or
# "undocking".
See nodes/base.py's StubActionNode.
"""
from .base import StubActionNode


class DockRobotNode(StubActionNode):
    TAG = "DockRobot"
    REQUIRED_ATTRS = ("dock_method",)
    MISSING = "it does not drive to or from a dock"
