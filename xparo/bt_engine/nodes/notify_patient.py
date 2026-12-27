"""NotifyPatient: in XPARO World it only shows a text bubble.

On a robot it FAILS with "not available on this robot yet": no screen, light,
buzzer or app message is wired to it.
# TODO(hardware): whatever this robot notifies a recipient with.
See nodes/base.py's StubActionNode.
"""
from .base import StubActionNode


class NotifyPatientNode(StubActionNode):
    TAG = "NotifyPatient"
    REQUIRED_ATTRS = ("tray",)
    MISSING = "it has no way to notify a patient"
