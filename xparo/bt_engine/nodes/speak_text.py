"""SpeakText: in XPARO World the browser speaks the text.

On a robot it FAILS with "not available on this robot yet": there is no
text-to-speech here.
# TODO(hardware): this robot's speech output.
See nodes/base.py's StubActionNode.
"""
from .base import StubActionNode


class SpeakTextNode(StubActionNode):
    TAG = "SpeakText"
    REQUIRED_ATTRS = ("text",)
    MISSING = "it has no voice"
