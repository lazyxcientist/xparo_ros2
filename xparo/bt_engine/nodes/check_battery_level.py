"""CheckBatteryLevel: in XPARO World it compares the simulated battery with min_level.

On a robot it FAILS with "not available on this robot yet": the robot package
reads no battery (no /battery_state subscription), so it can't tell.
# TODO(hardware): compare real battery telemetry with min_level.
See nodes/base.py's StubActionNode.
"""
from .base import StubActionNode


class CheckBatteryLevelNode(StubActionNode):
    TAG = "CheckBatteryLevel"
    REQUIRED_ATTRS = ("min_level",)
    MISSING = "it does not read a battery"
