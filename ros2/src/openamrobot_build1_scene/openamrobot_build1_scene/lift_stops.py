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
# No-load lift speed and stall time of the model: FULL_SPEED_MM_S and the OD default 0x2101:19 stall_ms of the vendored
# ctl017_emulator.py / ctl017_od_v1.py at openamr-platform-sw ddd20ab. Both TODO(Evans) there, not measurements.
FULL_SPEED_MM_S = 18.0
STALL_MS = 300
# The count difference between two visits may differ from the Gazebo travel between them by this much: the reported count is
# an integer (one count of rounding at each end) and the model drops joint motion below 0.02 mm per step only until it adds up.
COUNT_VS_TRAVEL_TOLERANCE = 2.0
# The emulator values above, by the names the vendored model uses (checked against the installed model by the scenarios).
# After a stall (F03) the model marks the position not valid until homing: the #177 fix of the vendored ctl017_emulator.py.
F03_INVALIDATES_POSITION = True
MODEL_NAMES = {"MM_PER_HALL": MM_PER_HALL, "SENSOR_POS_MM": list(SENSOR_POSITIONS_MM), "FULL_SPEED_MM_S": FULL_SPEED_MM_S}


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


def count_minus_travel(count_a, count_b, truth_a_m, truth_b_m):
    """The Hall count difference between two readings minus the Gazebo travel between them, in counts. Unlike the difference
    against the model pitch, this one is not given by the arrival window: a count that loses or gains travel shows here."""
    return (count_b - count_a) - (truth_b_m - truth_a_m) * 1000.0 / MM_PER_HALL


def stall_travel_mm(speed_mm_s=FULL_SPEED_MM_S, stall_ms=STALL_MS):
    """How far the lift drives with no Hall pulse before the model raises F03: speed times the stall time (18 mm/s x 300 ms =
    5.4 mm at the model values). Emulator values, TODO(Evans)."""
    return speed_mm_s * stall_ms / 1000.0


def no_resume_window_s(timeout_ms, period_ms, no_motion_m, speed_mm_s=FULL_SPEED_MM_S, cycles=6):
    """The Gazebo time a scenario watches for a lift that moves again by itself. A resume needs a fresh permit, which the
    CTL-017 sees at the latest one keep-alive period after the permit returns and keeps for the freshness time; the window
    covers `cycles` of (freshness time + keep-alive period), plus the time a resumed lift needs at full speed to travel
    `no_motion_m`, the motion threshold. At the SIL values (200 ms, 50 ms, 3 mm, 18 mm/s) that is 1.67 s."""
    if timeout_ms <= 0 or period_ms <= 0 or cycles < 1:
        raise ValueError("the permit timeout, the keep-alive period and the cycles must be above 0")
    return cycles * (timeout_ms + period_ms) / 1000.0 + no_motion_m * 1000.0 / speed_mm_s


def model_mismatches(model):
    """`model` is the vendored ctl017_emulator module (or anything with the same names). -> the names whose value differs
    from this table, with both values; empty when the table is the model's."""
    out = []
    for name, value in MODEL_NAMES.items():
        theirs = getattr(model, name, None)
        theirs = list(theirs) if isinstance(theirs, (list, tuple)) else theirs
        if theirs != value:
            out.append(f"{name}: here {value}, model {theirs}")
    stall = [row[6] for row in getattr(model, "OD_V1", ()) if tuple(row[:2]) == (0x2101, 19)]
    if stall != [STALL_MS]:
        out.append(f"stall_ms (0x2101:19 default): here {STALL_MS}, model {stall[0] if stall else None}")
    f03 = getattr(model, "F03", None)
    invalidates = f03 is not None and bool(getattr(model, "INVALIDATES_POSITION", 0) & (1 << (f03 - 1)))
    if invalidates != F03_INVALIDATES_POSITION:
        out.append(f"F03 in INVALIDATES_POSITION: here {F03_INVALIDATES_POSITION}, model {invalidates} "
                   "(the stall rows of scn19 need a model with the #177 fix)")
    return out


def check_hall_counts(counts):
    """`counts` is {stop: Hall count read with the lift at that stop}. -> {(a, b): error in counts}, the difference of the
    counts minus the difference the model says, for every pair seen. Pure bookkeeping: the caller judges the errors."""
    errors = {}
    stops = sorted(counts)
    for i, a in enumerate(stops):
        for b in stops[i + 1:]:
            errors[(a, b)] = (counts[b] - counts[a]) - hall_delta(a, b)
    return errors
