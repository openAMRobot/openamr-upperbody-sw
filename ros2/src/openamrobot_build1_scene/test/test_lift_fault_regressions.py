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
    # review of 4075c69, point 2: the stall, and later its removal, must be seen applied by the CTL-017 node
    ("stall_lost", "did not report the stall injection applied"),
    ("stall_clear_lost", "did not report stall-clear applied"),
    # review of 4075c69, point 3: an accepted command needs R_OK and the drive from that move; STOP needs its own R_OK
    ("drive_not_from_move", "neither a refusal for the position"),
    ("stop_dropped_after_clear", "the stop after the accepted position command was answered with cmd_result None"),
    # review of 4075c69, point 4: lift readings that stop in a window leave it unproven, not motion-free
    ("readings_stop_after_clear", "were not fresh through the window"),
    # review of 0a36fc9, point 3: a move answered R_OK that does not drive is not credited with a later command's drive
    ("later_move_drives", "not under the position command (sequence"),
    # review of 0a36fc9, point 4: NaN lift positions, or host status and emulator state that stop, leave the window unproven
    ("nan_readings_after_clear", "had no finite lift_joint position in the window"),
    ("state_stops_after_clear", "state messages for the no-HOMING check on /sil/lift/status were not fresh"),
    # review of 4c50d74, point 4: both state topics send {} for a second, with a rehome in place inside it
    ("empty_state_after_clear", "state messages for the no-HOMING check on /sil/lift/status were not fresh"),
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
    ("stale_status_after_clear", "did not answer the clear-fault command"),
    ("late_status_restores_position", "hall_supply_position_reported_after_clear = True"),
    ("late_status_restores_position", "hall_supply_homed_after_clear = True"),
    # review of aee4de4, point 3: the checks read the clear frame they matched, not the next frame (32 mm and homed, then
    # a faulted frame with no position)
    ("clear_frame_reports_position", "hall_supply_position_reported_after_clear = True"),
    ("clear_frame_reports_position", "hall_supply_homed_after_clear = True"),
    # review of 4075c69, point 1: the clear's own answer frame is the one scored, even when the bad frame shows only once
    ("clear_answer_bad_once", "hall_supply_position_reported_after_clear = True"),
    ("clear_answer_bad_once", "hall_supply_homed_after_clear = True"),
    ("clear_answer_not_ok", "the clear-fault command was answered with cmd_result 7, not R_OK"),
    # review of 0a36fc9, point 4: scn20 with NaN lift positions in its windows, or no fresh state for its no-motion check
    ("nan_readings_after_clear", "had no finite lift_joint position in the window"),
    ("state_stops_after_clear", "state messages for the no-HOMING check on /sil/lift/status were not fresh"),
    # review of 4c50d74, point 4: one NaN at the halt is the travel check's start; a 5.4 mm creep after the refused move must
    # still fail, as it does with a finite start (the control)
    ("nan_at_halt", "the starting position of the travel check is not finite"),
    ("nan_at_halt", "hall_supply_lift_moved_after_refused_move = True"),
    ("creep_after_refused", "hall_supply_lift_moved_after_refused_move = True"),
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


@pytest.mark.parametrize("scenario, fault", [("scn18_lift_faults", "resume"), ("scn19_lift_stall", "stall_lost"),
                                             ("scn20_lift_hall_supply", "clear_answer_not_ok"),
                                             ("scn19_lift_stall", None), ("scn20_lift_hall_supply", None),
                                             # review of 0a36fc9, point 5: an error with the host status unreadable and a STOP lost
                                             ("scn19_lift_stall", "status_lost_at_stop")])
def test_the_lift_is_stopped_and_the_permit_withdrawn_on_exit(scenario, fault):
    # review of 4075c69, point 5: whatever the scenario ends on, the drive is off and the permit withdrawn
    _, _, text = run(scenario, *([fault] if fault else []))
    end = [line for line in text.splitlines() if line.startswith("STAND-IN END")][-1]
    assert "drive_on=False" in end and "permit_on=False" in end, end
    # review of bff7097 (Brinex45): the exit's own STOP is the last command, so a scenario exit without it is caught even
    # where the withdrawn permit alone would halt the stand-in's drive
    assert "last_command=-1" in end, end


def test_no_qualifying_clear_frame_leaves_the_rows_unscored():
    # review of 4075c69, point 1: with no clear frame that qualifies, the run fails and the two rows are not scored
    result, reason, text = run("scn20_lift_hall_supply", "clear_answer_not_ok")
    assert result == "FAIL", reason
    assert "hall_supply_position_reported_after_clear" not in text
    assert "hall_supply_homed_after_clear" not in text
