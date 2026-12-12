# SPDX-License-Identifier: MIT
"""The three indexed lift stops and what the Hall count says about them (RC2-D03). No ROS import.

The lift has no absolute encoder. The CTL-017 counts Hall pulses, takes a reference at a stop sensor (homing) and reports a
position from the count since that reference. The three stops are the sensor positions of the v1 object dictionary
(0x2100:01..03). `lift_joint` is zero at L1000, so the joint positions are the dictionary positions minus the first one.

Every number below is a value of the CTL-017 emulator model (openamr-platform-fw can_sil/ctl017_emulator.py, as vendored by
openamr-platform-sw openamrobot_sil), which marks each as TODO(Evans): pitch of one Hall count, sensor positions, stroke. They are
simulation values, not measurements of the column. Open item #10 holds the ruling for the real ones. Nothing here is a limit
of the real lift.

Simulation only. Not hardware, physical acceptance or safety evidence.
"""

STOP_NAMES = ("L1000", "L1175", "L1350")
# 0x2100:01..03 defaults of the v1 dictionary, mm from the lower end of the travel. TODO(Evans): physical sensor positions.
SENSOR_POSITIONS_MM = (5.0, 180.0, 355.0)
# One Hall count in mm. TODO(Evans): confirm for the ordered column model (open item #10, counts per mm).
MM_PER_HALL = 0.2092
# lift_joint is zero at L1000 (the SRDF states L1000, L1175 and L1350 are 0.0, 0.175 and 0.350 m).
JOINT_POSITIONS_M = tuple(round((p - SENSOR_POSITIONS_MM[0]) / 1000.0, 6) for p in SENSOR_POSITIONS_MM)
# The arrival window the scenarios use on /joint_states (rig.LIFT_STOP_TOLERANCE_M), a simulation acceptance value.
ARRIVAL_WINDOW_M = 0.003


def hall_delta(from_stop, to_stop):
    """Hall counts between two stops, signed, as the model counts them. Float: the model accumulates fractions of a count."""
    return (SENSOR_POSITIONS_MM[to_stop] - SENSOR_POSITIONS_MM[from_stop]) / MM_PER_HALL


def hall_tolerance(window_m=ARRIVAL_WINDOW_M):
    """The arrival window in Hall counts, plus the one count of rounding the reported count carries."""
    return window_m * 1000.0 / MM_PER_HALL + 1.0


def pair_tolerance(window_m=ARRIVAL_WINDOW_M):
    """The count difference between two arrivals may be off by the window at each end."""
    return 2.0 * window_m * 1000.0 / MM_PER_HALL + 1.0


def stop_from_hall(count, reference_count, reference_stop, tolerance=None):
    """The stop index (0, 1 or 2) a Hall `count` is at, given the count seen at a known stop; None when it is at none of them.

    A count between stops, or an unknown reference, is never rounded to the nearest stop: the lift is either at an indexed stop
    or at none (the rule of CTL-017 `active_stop`)."""
    if count is None or reference_count is None or reference_stop not in (0, 1, 2):
        return None
    tolerance = hall_tolerance() if tolerance is None else tolerance
    matches = [stop for stop in range(3) if abs((count - reference_count) - hall_delta(reference_stop, stop)) <= tolerance]
    return matches[0] if len(matches) == 1 else None


def check_hall_counts(counts):
    """`counts` is {stop: Hall count read with the lift at that stop}. -> {(a, b): error in counts}, the difference of the
    counts minus the difference the model says, for every pair seen. Pure bookkeeping: the caller judges the errors."""
    errors = {}
    stops = sorted(counts)
    for i, a in enumerate(stops):
        for b in stops[i + 1:]:
            errors[(a, b)] = (counts[b] - counts[a]) - hall_delta(a, b)
    return errors
