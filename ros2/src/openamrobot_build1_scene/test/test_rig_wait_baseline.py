# SPDX-License-Identifier: MIT
"""Rig.wait measures its budget from the first Gazebo sample, not from construction (openamr-upperbody-sw #161).

A scenario node starts at Gazebo time 0 and the first /clock message sets it to the twin's current age. The old
baseline was read at construction, so against a twin that had been running for a couple of minutes the whole 120 s
budget expired on the first poll and `wait_ready` raised "Gazebo did not start: no /clock or no ground truth" - the
one failure a reader of the quick start meets by pausing to read the readiness section.

These tests drive `Rig.wait` through a stand-in clock; no ROS graph runs.
"""
from openamrobot_build1_scene import rig as rig_module
from openamrobot_build1_scene.rig import Rig


class Log:
    def __init__(self):
        self.events = []

    def event(self, text):
        self.events.append(text)

    def quantity(self, *args, **kwargs):
        pass


class Clock:
    """Returns the given samples in order, then repeats the last one."""

    def __init__(self, samples):
        self.samples = list(samples)

    def __call__(self):
        return self.samples.pop(0) if len(self.samples) > 1 else self.samples[0]


def make_rig(samples):
    rig = object.__new__(Rig)          # no node: wait() reads only sim_time() and log
    setattr(rig, "sim_time", Clock(samples))
    setattr(rig, "log", Log())
    return rig


def test_a_clock_jump_at_the_first_message_does_not_spend_the_budget():
    """The twin is already 450 s old; the condition holds on the third poll."""
    rig = make_rig([0.0, 450.0, 450.0, 450.0])
    polls = {"n": 0}

    def condition():
        polls["n"] += 1
        return polls["n"] >= 3

    assert rig.wait(condition, sim_s=120.0, step=0.0) is True
    assert polls["n"] >= 3, "the condition must be polled after the clock jump"


def test_the_budget_still_expires_after_the_first_sample():
    """450 s at the first sample, 600 s later: 150 s of Gazebo time is past the 120 s budget."""
    rig = make_rig([0.0, 450.0, 600.0])
    assert rig.wait(lambda: False, sim_s=120.0, step=0.0) is False


def test_a_clock_that_never_arrives_falls_back_to_the_wall_limit(monkeypatch):
    """No /clock at all: sim time stays zero, so only the wall limit can end the wait."""
    ticks = iter([0.0] + [1.0e6] * 10)
    monkeypatch.setattr(rig_module.time, "monotonic", lambda: next(ticks, 1.0e6))
    rig = make_rig([0.0])
    assert rig.wait(lambda: False, sim_s=1.0, step=0.0) is False
    assert rig.log.events, "the wall limit must be recorded in the log"
