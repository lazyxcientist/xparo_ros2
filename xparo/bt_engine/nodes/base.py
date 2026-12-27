"""Behaviour Tree redesign Phase 9/10: shared helpers for leaf node
implementations. A leaf's raw XML attributes may be literal values or
"{blackboard_key}" substitutions (BT.CPP's port-remapping syntax) --
resolve_attrs() resolves the latter against the shared blackboard dict.
Resolution happens at tick time (inside a node's own update(), calling
this fresh every tick), not once at build time in tree_builder.py --
blackboard values can change between ticks, e.g. a Script node earlier in
the same Sequence assigning a value a later sibling reads.
"""
import re

import py_trees
from py_trees import common

_PLACEHOLDER_RE = re.compile(r"^\{([A-Za-z_][A-Za-z0-9_]*)\}$")


class BlackboardKeyError(Exception):
    pass


def resolve_attrs(raw_attrs, blackboard, required=()):
    """Returns a new dict with every "{name}" value replaced by
    blackboard[name]; literal values pass through unchanged. `required`
    lists attribute names that must resolve to something other than None
    (missing entirely, or a "{name}" pointing at an unset blackboard key)
    -- raises BlackboardKeyError naming exactly which one, rather than a
    leaf node discovering a None deep inside its own logic.
    """
    resolved = {}
    for key, raw_value in raw_attrs.items():
        match = _PLACEHOLDER_RE.match(raw_value)
        if match:
            resolved[key] = blackboard.get(match.group(1))
        else:
            resolved[key] = raw_value

    for key in required:
        if resolved.get(key) is None:
            raise BlackboardKeyError(f"{key!r} is required but resolved to None (raw: {raw_attrs.get(key)!r})")
    return resolved


def write_output(raw_attrs, blackboard, key, value):
    """The direct mirror of resolve_attrs' own input-side "{blackboard_key}"
    convention, but for outputs: an output port's raw XML attribute value
    IS the target blackboard key itself (a literal name, no braces) --
    <Navigate distance_remaining="nav.distance" /> writes
    blackboard["nav.distance"], not blackboard["distance_remaining"]. A
    port with no attribute at all (this output was never wired to
    anything by whoever placed the node) is a silent no-op, not an error
    -- an unmapped output is a normal, valid choice, not a mistake to
    raise BlackboardKeyError over the way a missing *required input* is.
    """
    target = raw_attrs.get(key)
    if target:
        blackboard[target] = value


class StubActionNode(py_trees.behaviour.Behaviour):
    """Base for the action nodes XPARO World acts out and a robot has nothing
    behind yet (no speech, sound, dock, battery reading, delivery queue...).

    On a robot such a node FAILS, and the task report says it is not
    available on this robot yet. It used to wait 0.3 s and return SUCCESS, so
    a task that spoke, docked or checked the battery "passed" without doing
    any of it (I7-5): a false success is worse than a missing feature.
    Subclasses set TAG, REQUIRED_ATTRS (a missing input is reported first)
    and MISSING, what the robot lacks, in words.
    """

    PLACEHOLDER = True     # it fails every time: no retry is asked for (executor._failure_path)

    TAG = "StubAction"
    REQUIRED_ATTRS = ()
    MISSING = "nothing on the robot does this"

    def __init__(self, name, attrs, blackboard):
        super().__init__(name=name)
        self.attrs = attrs
        self.blackboard = blackboard

    def update(self):
        try:
            resolve_attrs(self.attrs, self.blackboard, required=self.REQUIRED_ATTRS)
        except BlackboardKeyError as e:
            self.feedback_message = str(e)
            return common.Status.FAILURE
        self.feedback_message = (f"{self.TAG} is not available on this robot yet: {self.MISSING}. "
                                 f"For the real thing, write a code node")
        return common.Status.FAILURE
