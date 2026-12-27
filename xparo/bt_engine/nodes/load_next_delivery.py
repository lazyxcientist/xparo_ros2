"""LoadNextDelivery: in XPARO World it only shows a text bubble.

On a robot it FAILS with "not available on this robot yet": there is no
delivery queue to load from.
# TODO(hardware): a real delivery source (task params are the likely one).
See nodes/base.py's StubActionNode.
"""
from .base import StubActionNode


class LoadNextDeliveryNode(StubActionNode):
    TAG = "LoadNextDelivery"
    REQUIRED_ATTRS = ()
    MISSING = "it has no delivery queue"
