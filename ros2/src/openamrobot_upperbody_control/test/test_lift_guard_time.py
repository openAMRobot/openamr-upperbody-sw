# SPDX-License-Identifier: MIT
"""Every way the lift guard's clock and its inputs' receipt times can line up, one test each (review of #189, 21 Dec 2026). The
guard's time is the node clock at receipt (sim time in Gazebo); it must fail closed: blocked whenever it cannot be sure that fresh
inputs have shown the arms stowed and the base stopped for the whole hold. No ROS runtime."""
import math

import pytest

from openamrobot_upperbody_control import lift_guard as lg

HOLD = lg.DEFAULTS["base_stopped_hold_s"]
TIMEOUT = lg.DEFAULTS["state_timeout_s"]
STEP = 0.05
PARK = {side: {j: (0.1 if j.endswith("joint4") else 0.0) for j in lg.ARM_JOINTS[side]} for side in lg.SIDES}


def logic(**config):
    return lg.LiftGuardLogic({side: (PARK[side],) for side in lg.SIDES}, config)


def arms(guard, now):
    for side in lg.SIDES:
        joints = lg.ARM_JOINTS[side]
        guard.on_joint_state(joints, [PARK[side][j] for j in joints], now)
        guard.on_controller_state(side, joints, [PARK[side][j] for j in joints], [0.0] * len(joints), now)


def odom(guard, now, speed=0.0):
    guard.on_odometry((speed, 0.0, 0.0), (0.0, 0.0, 0.0), now)


def steady(guard, start, end, step=STEP, with_arms=True):
    """Stopped odometry (and the arms) every `step` s from `start` to `end`, both included."""
    count = max(1, int(round((end - start) / step)))
    for i in range(count + 1):
        now = start + (end - start) * i / count
        if with_arms:
            arms(guard, now)
        odom(guard, now)


def allowed_after_full_hold(start=100.0, **config):
    guard = logic(**config)
    steady(guard, start, start + config.get("base_stopped_hold_s", HOLD))
    assert guard.evaluate(start + config.get("base_stopped_hold_s", HOLD)) == ()
    return guard


# --- start-up and the hold ---------------------------------------------------------------------------------------------------------------
def test_01_startup_with_no_odometry_is_missing():
    guard = logic()
    arms(guard, 100.0)
    assert guard.evaluate(100.0) == (lg.ODOM_MISSING,)


def test_02_the_first_stopped_sample_starts_the_hold():
    guard = logic()
    steady(guard, 100.0, 100.0 + HOLD - STEP)
    assert guard.evaluate(100.0 + HOLD - STEP) == (lg.BASE_MOVING,)


def test_03_the_hold_boundary_is_exact():
    guard = logic()
    steady(guard, 100.0, 100.4)
    arms(guard, 100.0 + HOLD - 1e-6)
    odom(guard, 100.0 + HOLD - 1e-6)
    assert guard.evaluate(100.0 + HOLD - 1e-6) == (lg.BASE_MOVING,)
    arms(guard, 100.0 + HOLD)
    odom(guard, 100.0 + HOLD)
    assert guard.evaluate(100.0 + HOLD) == ()


def test_04_motion_during_the_hold_restarts_it():
    guard = logic()
    steady(guard, 100.0, 100.3)
    arms(guard, 100.35)
    odom(guard, 100.35, speed=0.2)
    steady(guard, 100.4, 100.4 + HOLD - STEP)
    assert guard.evaluate(100.4 + HOLD - STEP) == (lg.BASE_MOVING,)
    steady(guard, 100.4 + HOLD - STEP, 100.4 + HOLD)
    assert guard.evaluate(100.4 + HOLD) == ()


def test_05_a_speed_at_the_threshold_is_moving():
    guard = logic()
    for i in range(int(2 * HOLD / STEP) + 1):
        now = 100.0 + i * STEP
        arms(guard, now)
        odom(guard, now, speed=lg.DEFAULTS["base_linear_speed_max"])
    assert guard.evaluate(100.0 + 2 * HOLD) == (lg.BASE_MOVING,)


def test_06_a_hold_longer_than_the_timeout_needs_fresh_samples_all_through():
    guard = logic(base_stopped_hold_s=2.0)
    steady(guard, 100.0, 101.95)
    assert guard.evaluate(101.95) == (lg.BASE_MOVING,)
    steady(guard, 101.95, 102.0)
    assert guard.evaluate(102.0) == ()


# --- freshness and gaps ------------------------------------------------------------------------------------------------------------------
def test_07_odometry_exactly_at_the_timeout_is_fresh_and_just_over_it_is_stale():
    guard = allowed_after_full_hold()
    last = 100.0 + HOLD
    arms(guard, last + TIMEOUT)
    assert guard.evaluate(last + TIMEOUT) == ()
    arms(guard, last + TIMEOUT + 1e-6)
    assert guard.evaluate(last + TIMEOUT + 1e-6) == (lg.ODOM_STALE,)


def test_08_a_gap_of_exactly_the_timeout_keeps_the_hold():
    guard = logic()
    steady(guard, 100.0, 100.0 + HOLD, step=TIMEOUT)
    assert guard.evaluate(100.0 + HOLD) == ()


def test_09_samples_slower_than_the_timeout_never_allow_the_lift():
    guard = logic()
    now = 100.0
    while now < 103.0:
        arms(guard, now)
        odom(guard, now)
        assert guard.evaluate(now) != (), f"allowed at {now:.2f} s from samples {TIMEOUT + 0.01} s apart"
        now += TIMEOUT + 0.01


def test_10_the_first_sample_after_stale_odometry_restarts_the_hold():
    guard = allowed_after_full_hold()
    back = 100.0 + HOLD + 3 * TIMEOUT
    arms(guard, back)
    assert guard.evaluate(back) == (lg.ODOM_STALE,)
    odom(guard, back)
    assert guard.evaluate(back) == (lg.BASE_MOVING,)
    steady(guard, back, back + HOLD - STEP)
    assert guard.evaluate(back + HOLD - STEP) == (lg.BASE_MOVING,)
    steady(guard, back + HOLD - STEP, back + HOLD)
    assert guard.evaluate(back + HOLD) == ()


def test_11_a_repeated_stamp_does_not_advance_the_hold():
    guard = logic()
    for _ in range(20):
        arms(guard, 100.0)
        odom(guard, 100.0)
    assert guard.evaluate(100.0) == (lg.BASE_MOVING,)


def test_12_a_stopped_clock_never_completes_a_hold():
    guard = logic()
    for _ in range(50):
        arms(guard, 100.0)
        odom(guard, 100.0)
        assert guard.evaluate(100.0) == (lg.BASE_MOVING,)


# --- a clock that goes backwards ---------------------------------------------------------------------------------------------------------
def test_13_a_rewind_with_no_new_odometry_stays_blocked_through_catch_up():
    """Evans's sequence on 037ef94: the last stopped odometry at 100.00 s, a rewind to 99.00 s, then 100.125 s with no new odometry."""
    guard = logic()
    steady(guard, 99.0, 100.0)
    assert guard.evaluate(100.0) == ()
    assert lg.ODOM_STALE in guard.evaluate(99.0)
    arms(guard, 100.125)
    assert guard.evaluate(100.125) == (lg.ODOM_STALE,)
    assert guard.evaluate(100.3) == (lg.ODOM_STALE,)
    first = 100.35                                            # the first new stopped sample: the full hold from here
    steady(guard, first, first + HOLD - STEP)
    assert guard.evaluate(first + HOLD - STEP) == (lg.BASE_MOVING,)
    steady(guard, first + HOLD - STEP, first + HOLD)
    assert guard.evaluate(first + HOLD) == ()


def test_14_after_a_rewind_the_hold_starts_from_the_first_new_stopped_sample():
    guard = logic()
    steady(guard, 99.0, 100.0)
    assert guard.evaluate(99.0) != ()
    steady(guard, 99.0, 99.0 + HOLD - STEP)                  # the new timeline, from the rewound time
    assert guard.evaluate(99.0 + HOLD - STEP) == (lg.BASE_MOVING,)
    steady(guard, 99.0 + HOLD - STEP, 99.0 + HOLD)
    assert guard.evaluate(99.0 + HOLD) == ()


def test_15_an_odometry_sample_received_earlier_than_the_last_one_restarts_the_hold():
    guard = allowed_after_full_hold()
    arms(guard, 100.0 + HOLD - 0.1)
    odom(guard, 100.0 + HOLD - 0.1)                           # receipt time behind the last sample's
    assert guard.evaluate(100.0 + HOLD - 0.1) == (lg.BASE_MOVING,)
    assert guard.evaluate(100.0 + HOLD) != ()


def test_16_arm_states_from_before_a_rewind_do_not_count_after_catch_up():
    guard = logic()
    steady(guard, 99.0, 100.0)
    assert guard.evaluate(99.0) != ()                         # rewind
    steady(guard, 99.0, 100.2, with_arms=False)               # new odometry, but no new arm state
    for side in lg.SIDES:                                     # a new controller state without new joints is not enough either
        joints = lg.ARM_JOINTS[side]
        guard.on_controller_state(side, joints, [PARK[side][j] for j in joints], [0.0] * len(joints), 100.2)
    assert guard.evaluate(100.2) == (lg.ARM_STATE_STALE,)
    arms(guard, 100.2)
    assert guard.evaluate(100.2) == ()


def test_17_a_not_a_number_time_blocks_and_needs_new_inputs():
    guard = allowed_after_full_hold()
    assert guard.evaluate(float("nan")) != ()
    assert guard.evaluate(100.0 + HOLD) != (), "the samples from before the NaN must not count again"


@pytest.mark.parametrize("now", [float("inf"), -float("inf")])
def test_18_an_infinite_time_blocks(now):
    guard = allowed_after_full_hold()
    assert guard.evaluate(now) != ()


def test_19_a_not_a_number_receipt_time_never_counts():
    guard = logic()
    steady(guard, 100.0, 100.4)
    odom(guard, float("nan"))
    arms(guard, 100.6)
    assert guard.evaluate(100.6) != ()


# --- the node's timers, as pure functions ------------------------------------------------------------------------------------------------
def test_20_the_activation_timeout_counts_from_the_rewound_time():
    since, overdue = lg.activation_overdue((), "inactive", 100.0, 99.0, 2.0)
    assert (since, overdue) == (99.0, False)
    assert lg.activation_overdue((), "inactive", since, 101.01, 2.0) == (99.0, True)


@pytest.mark.parametrize("sent, now, overdue", [
    (100.0, 100.0, False),
    (100.0, 103.0, False),            # switch_timeout_s 2.0 + 1 s
    (100.0, 103.01, True),
    (100.0, 99.0, True),              # the clock went back past the request: it can no longer be timed, so it is dropped and re-asked
    (100.0, float("nan"), True),
])
def test_21_an_unanswered_switch_request_is_dropped_after_its_timeout_or_a_rewind(sent, now, overdue):
    assert lg.switch_request_overdue(sent, now, 2.0) is overdue


@pytest.mark.parametrize("codes, listed, pending, dropped, expected", [
    ((lg.ODOM_STALE,), "inactive", None, "active", "inactive"),    # the activation was dropped on a rewind: stop at once
    ((lg.ODOM_STALE,), "inactive", None, None, None),              # nothing was asked: nothing to stop
    ((lg.ODOM_STALE,), "active", None, "inactive", "inactive"),    # a dropped stop is asked again
    ((), "inactive", None, "active", None),                        # nothing blocks: the activation is asked again next time
    ((lg.ODOM_STALE,), "inactive", "inactive", "active", None),    # a stop is already in flight
])
def test_22_a_dropped_activation_still_gets_its_deactivation(codes, listed, pending, dropped, expected):
    """Review of #189 (21 Dec 2026): an activation pending when the clock rewound was dropped and forgotten, and no stop was sent until a
    list reported it active."""
    assert lg.switch_to_request(codes, listed, lg.pending_for_decision(pending, dropped)) == expected
