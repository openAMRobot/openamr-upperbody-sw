# SPDX-License-Identifier: MIT
"""A blocked run that already recorded a failed check ends FAIL, never BLOCKED. No ROS import."""
import os

from openamrobot_build1_scene.outcome import blocked_outcome

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def test_a_block_without_a_failed_check_is_blocked():
    assert blocked_outcome([], "no /clock") == ("BLOCKED", "no /clock")


def test_a_block_after_a_failed_check_is_fail_and_names_both():
    result, reason = blocked_outcome(["stall: the lift did not return to L1000"], "the CTL-017 model faulted")
    assert result == "FAIL"
    assert reason.startswith("stall: the lift did not return to L1000") and "then blocked: the CTL-017 model faulted" in reason


def test_rig_run_uses_it_for_every_blocked_run():
    with open(os.path.join(PACKAGE, "openamrobot_build1_scene", "rig.py"), encoding="utf-8") as f:
        text = f.read()
    body = text[text.index("    except Blocked as blocked:"):text.index("    except ScenarioFailed as failed:")]
    assert "blocked_outcome(log.failures" in body and 'result, reason = "BLOCKED"' not in body
