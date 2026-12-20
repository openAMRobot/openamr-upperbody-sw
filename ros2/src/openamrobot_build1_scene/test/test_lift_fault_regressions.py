# SPDX-License-Identifier: MIT
"""Regressions for the lift fault scenarios (RC2-D03, review of 95e0f0f on #156): each case makes a stand-in of the pinned
CTL-017 misbehave in one way a reviewer named, and the scenario has to end FAIL, never PASS or the #177 XFAIL. The stand-in
is lift_stand_in.py, run in a subprocess with ROS stubbed: no simulator, no emulator, no CAN. As pinned, scn18 and scn20
pass and scn19 ends XFAIL on its two #177 rows."""
import os
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))


def run(scenario, *faults):
    done = subprocess.run([sys.executable, os.path.join(HERE, "lift_stand_in.py"), scenario, *faults],
                          capture_output=True, text=True, timeout=300, cwd=HERE)
    assert done.returncode == 0, done.stderr[-2000:]
    last = done.stdout.strip().splitlines()[-1]
    result, _, reason = last.partition(" ")
    return result, reason, done.stdout


@pytest.mark.parametrize("scenario, result", [("scn18_lift_faults", "PASS"), ("scn19_lift_stall", "XFAIL"),
                                              ("scn20_lift_hall_supply", "PASS")])
def test_the_pinned_behaviour(scenario, result):
    assert run(scenario)[0] == result


def test_the_177_rows_are_the_only_xfail_and_never_a_pass():
    result, reason, text = run("scn19_lift_stall")
    assert result == "XFAIL"
    assert reason.count("XFAIL (#177)") == 2
    assert "FAILED CHECK" not in text


@pytest.mark.parametrize("fault, expected", [
    # review point 1: a dropped command, or a wrong error, after the CLEAR is not the #177 XFAIL
    ("drop_after_clear", "did not answer the position command after the clear"),
    ("wrong_error_after_clear", "answered with cmd_result 3"),
    # review point 2: a brief rehome that moves 5.4 mm and comes back inside the window
    ("rehome_after_clear", "stall_homing_started_after_clear = True"),
    ("rehome_after_clear", "stall_moves_after_clear = True"),
    # review of aee4de4, point 1: the result is the one of the frame that answered the move, not of a later frame
    ("extra_command_after_clear", "answered with cmd_result 3"),
    # review of aee4de4, point 2: a stopped Gazebo clock ends the window on its wall limit; a short window fails
    ("clock_stops_after_clear", "of the 1.667 s window elapsed in Gazebo time"),
    # the pinned model's own gap, as a control: an F03 that invalidates the position is an unexpected pass
    ("f03_invalidates", "XPASS"),
])
def test_scn19_fails(fault, expected):
    result, reason, _ = run("scn19_lift_stall", fault)
    assert result == "FAIL", reason
    assert expected in reason


@pytest.mark.parametrize("fault, expected", [
    # review point 3: the Hall supply must be seen low before it is seen high again
    ("hall_input_stuck_high", "did not report the Hall supply low"),
    # review point 3: after the CLEAR, only a host status newer than the clear counts; the old fault frame does not
    ("stale_status_after_clear", "no /sil/lift/status frame newer than the clear"),
    ("late_status_restores_position", "hall_supply_position_reported_after_clear = True"),
    ("late_status_restores_position", "hall_supply_homed_after_clear = True"),
    # review of aee4de4, point 3: the checks read the clear frame they matched, not the next frame (32 mm and homed, then
    # a faulted frame with no position)
    ("clear_frame_reports_position", "hall_supply_position_reported_after_clear = True"),
    ("clear_frame_reports_position", "hall_supply_homed_after_clear = True"),
])
def test_scn20_fails(fault, expected):
    result, reason, _ = run("scn20_lift_hall_supply", fault)
    assert result == "FAIL", reason
    assert expected in reason


@pytest.mark.parametrize("fault, expected", [
    ("resume", "permit_withdrawn_moves_again_without_new_command = True"),
    ("slip", "hall_count_minus_gazebo_travel"),
])
def test_scn18_fails(fault, expected):
    result, reason, text = run("scn18_lift_faults", fault)
    assert result == "FAIL", reason
    assert expected in text
