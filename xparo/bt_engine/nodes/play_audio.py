"""PlayAudio: in XPARO World it plays a chime.

On a robot it FAILS with "not available on this robot yet": nothing here plays
sound files.
# TODO(hardware): this robot's audio playback.
See nodes/base.py's StubActionNode.
"""
from .base import StubActionNode


class PlayAudioNode(StubActionNode):
    TAG = "PlayAudio"
    REQUIRED_ATTRS = ("file_path",)
    MISSING = "it does not play sound files"
