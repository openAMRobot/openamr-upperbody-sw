# SPDX-License-Identifier: MIT
"""The three indexed lift stops, their Hall counts and the lift fault scenario (RC2-D03), checked without a simulator. No ROS import.

Not a result of the simulation: scn18_lift_faults has to run in the stack for that. These pin the tables it uses to the files they
come from, and every reference key it reads to config/expected_reactions.yaml."""
import ast
import os
import re
import xml.etree.ElementTree as ET

import pytest

from conftest import PACKAGE_DIR, load_yaml
from openamrobot_build1_scene import lift_stops as ls

REPOSITORY = os.path.abspath(os.path.join(PACKAGE_DIR, os.pardir, os.pardir, os.pardir))
SRDF = os.path.join(REPOSITORY, "ros2", "src", "openamrobot_upperbody_moveit", "config", "openamrobot.srdf")


def source(*parts):
    with open(os.path.join(PACKAGE_DIR, *parts), encoding="utf-8") as f:
        return f.read()


def test_the_stops_are_the_srdf_states_of_the_lift_group():
    root = ET.fromstring(open(SRDF, encoding="utf-8").read())
    states = {s.get("name"): float(s.find("joint").get("value")) for s in root.findall("group_state") if s.get("group") == "lift"}
    assert states == dict(zip(ls.STOP_NAMES, ls.JOINT_POSITIONS_M)), "the lift stop table and the SRDF differ"


def test_the_rig_uses_the_same_joint_positions():
    tree = ast.parse(source("openamrobot_build1_scene", "rig.py"))
    values = [ast.literal_eval(n.value) for n in ast.walk(tree)
              if isinstance(n, ast.Assign) and any(getattr(t, "id", "") == "LIFT_STOP_M" for t in n.targets)]
    assert values == [ls.JOINT_POSITIONS_M]


def test_the_joint_zero_is_l1000_and_the_spacing_is_175_mm():
    assert ls.JOINT_POSITIONS_M == (0.0, 0.175, 0.35)
    assert ls.JOINT_POSITIONS_M == tuple(sorted(ls.JOINT_POSITIONS_M))


def test_the_hall_count_between_stops_follows_the_model_pitch():
    assert ls.hall_delta(0, 1) == pytest.approx(175.0 / ls.MM_PER_HALL)
    assert ls.hall_delta(0, 2) == pytest.approx(ls.hall_delta(0, 1) + ls.hall_delta(1, 2))
    assert ls.hall_delta(2, 0) == pytest.approx(-ls.hall_delta(0, 2))
    assert ls.hall_delta(1, 1) == 0.0


def test_the_arrival_window_in_counts_is_a_few_counts_wide_and_the_pair_window_is_twice_it():
    assert 14.0 < ls.hall_tolerance() - 1.0 < 15.0       # 3 mm at 0.2092 mm per count
    assert ls.pair_tolerance() - 1.0 == pytest.approx(2.0 * (ls.hall_tolerance() - 1.0))


def test_a_count_is_at_a_stop_or_at_none():
    base = 1000.0
    for stop in range(3):
        assert ls.stop_from_hall(base + ls.hall_delta(0, stop), base, 0) == stop
    assert ls.stop_from_hall(base + ls.hall_delta(0, 1) / 2.0, base, 0) is None, "between stops is no stop: no rounding to the nearest"
    assert ls.stop_from_hall(base + ls.hall_delta(0, 1) + 5.0, base, 0) == 1


def test_a_missing_input_is_no_stop():
    assert ls.stop_from_hall(None, 0, 0) is None
    assert ls.stop_from_hall(10, None, 0) is None
    assert ls.stop_from_hall(10, 0, None) is None
    assert ls.stop_from_hall(10, 0, 3) is None


def test_the_count_errors_are_the_difference_from_the_model():
    errors = ls.check_hall_counts({0: 100, 1: 100 + 836.5 + 2.0, 2: 100 + 1673.0})
    assert errors[(0, 1)] == pytest.approx(2.0, abs=0.1)
    assert errors[(0, 2)] == pytest.approx(0.0, abs=0.1)
    assert errors[(1, 2)] == pytest.approx(-2.0, abs=0.1)


def test_the_model_values_are_marked_as_evans_values():
    text = source("openamrobot_build1_scene", "lift_stops.py")
    assert text.count("TODO(Evans)") >= 3 and "#10" in text and "Simulation only" in text


def lift_function(name):
    tree = ast.parse(source("openamrobot_build1_scene", "scenarios.py"))
    return next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == name)


LIFT_SCENARIOS = {"lift_faults": {"lift_permit_withdrawn", "lift_permit_stale", "lift_motor_power_loss"},
                  "lift_stall": {"lift_stall"}, "lift_hall_supply": {"lift_hall_supply_loss"}}


def test_every_reference_key_the_scenarios_read_exists_and_every_one_is_read():
    reactions = load_yaml("config", "expected_reactions.yaml")["reactions"]
    reads = {}
    for function, names in LIFT_SCENARIOS.items():
        current = None
        for line in ast.unparse(lift_function(function)).splitlines():
            m = re.search(r"expected = ref\['(\w+)'\]\['expected'\]", line)
            if m:
                current = m.group(1)
                reads.setdefault(current, set())
            for key in re.findall(r"expected\['(\w+)'\]", line):
                assert current, line
                reads[current].add(key)
        assert {n for n in reads if n in names} == names, f"{function} reads {sorted(reads)}"
    for name, keys in reads.items():
        known = set(reactions[name]["expected"])
        assert keys <= known, (name, keys - known)
        assert known <= keys, f"{name}: reference keys the scenario never compares: {known - keys}"
    assert set(reads) == {n for names in LIFT_SCENARIOS.values() for n in names}


def test_the_scenario_is_registered_with_its_test_timeout_and_workflow_group():
    text = source("openamrobot_build1_scene", "scenarios.py")
    for number, name, function in (("18", "lift_faults", "lift_faults"), ("19", "lift_stall", "lift_stall"),
                                   ("20", "lift_hall_supply", "lift_hall_supply")):
        assert f'"scn{number}_{name}": ({function}, True, {{"arms": False}})' in text
        assert f"scn{number}_{name}:" in source("CMakeLists.txt")
        assert os.path.isfile(os.path.join(PACKAGE_DIR, "test", f"test_scn{number}_{name}.py"))


XFAIL_KEYS = {"position_valid_after_stall", "position_command_refused_after_clear"}   # rows the pinned model does not meet yet, each with log.expected_failure and its issue
XFAIL_ISSUE, XFAIL_FUNCTION = "#177", "lift_stall"


def _reaction_calls(function, method):
    """-> the reference keys passed as `expected[...]` to log.<method>(...) in the scenario function."""
    keys = []
    for node in ast.walk(lift_function(function)):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == method:
            keys += re.findall(r"expected\['(\w+)'\]", ast.unparse(node))
    return keys


def test_the_scenario_claims_no_safety_reaction():
    for name in LIFT_SCENARIOS:
        doc = ast.get_docstring(lift_function(name))
        assert "Simulation only" in doc and "lane H" in doc, name


def test_a_reaction_the_model_meets_today_fails_the_run_when_it_differs():
    """Review of cfa353b (Evans, 14 Dec 2026): every row with a reference is a check (log.checked, a mismatch fails the
    run). Only a row the model does not meet yet stays log.observed, and then with log.expected_failure and its issue."""
    for name in LIFT_SCENARIOS:
        checked, observed = _reaction_calls(name, "checked"), _reaction_calls(name, "observed")
        assert checked, f"{name}: no reaction is checked"
        assert set(observed) <= XFAIL_KEYS, f"{name}: reference rows that are only recorded: {set(observed) - XFAIL_KEYS}"
    stall = ast.unparse(lift_function("lift_stall"))
    assert stall.count("log.expected_failure(") == len(XFAIL_KEYS) and "'#177'" in stall


def test_checked_fails_the_log_on_a_mismatch_and_passes_on_a_match(tmp_path, monkeypatch):
    pytest.importorskip("rclpy", reason="rig.py imports rclpy; runs in the Build 1 scene CI")  # tracking: openAMRobot/openamr-upperbody-sw#16
    monkeypatch.setenv("BUILD1_LOG_DIR", str(tmp_path))
    from openamrobot_build1_scene.rig import Log
    log = Log("test_checked")
    log.checked("a_row", True, "bool", True, "reference")
    assert log.failures == []
    log.checked("b_row", True, "bool", False, "reference")
    assert len(log.failures) == 1 and "b_row" in log.failures[0]
    assert [q["kind"] for q in log.data["quantities"]] == ["checked", "checked"]
    with pytest.raises(ValueError):
        log.checked("c_row", True, "bool", None, "reference")


def test_a_low_real_time_factor_never_turns_a_lift_fault_into_blocked():
    """At the platform pin every CTL-017 timer runs on the Gazebo clock (#162), so a fault at a low real-time factor is a
    result: FAIL with the fault codes, as lift_go reports it. Review of cfa353b, point 4."""
    module = source("openamrobot_build1_scene", "scenarios.py")
    helper = module[module.index("def _lift_under_way("):module.index("def _lift_back_to_l1000(")]
    assert "Blocked" not in helper and "LIFT_MIN_RTF" not in helper
    assert "raise ScenarioFailed" in helper
    for name in LIFT_SCENARIOS:
        assert "Blocked" not in ast.unparse(lift_function(name)), name


# ------------------------------------------------------------------ the #177 expected failure is exactly as narrow as approved
def _expected_failures(tree):
    """-> [(function name, issue)] for every log.expected_failure(...) call in a module."""
    out = []
    for function in [n for n in tree.body if isinstance(n, ast.FunctionDef)]:
        for node in ast.walk(function):
            if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "expected_failure":
                issue = node.args[2]
                out.append((function.name, issue.value if isinstance(issue, ast.Constant) else ast.unparse(issue)))
    return out


def test_the_177_xfail_covers_two_scn19_rows_and_nothing_else():
    """Review of cfa353b (Evans, 14 Dec 2026), point 7. #177 covers the two firmware-owner rules of 13 Dec that the emulator does
    not meet: no valid position after a stall, and a position command refused after the clear. Only in scn19; every other row of
    the lift scenarios is checked."""
    tree = ast.parse(source("openamrobot_build1_scene", "scenarios.py"))
    calls = _expected_failures(tree)
    assert [c for c in calls if c[1] == XFAIL_ISSUE] == [(XFAIL_FUNCTION, XFAIL_ISSUE)] * len(XFAIL_KEYS)
    assert all(function not in LIFT_SCENARIOS for function, issue in calls if issue != XFAIL_ISSUE)
    assert set(_reaction_calls(XFAIL_FUNCTION, "observed")) == XFAIL_KEYS
    reactions = load_yaml("config", "expected_reactions.yaml")["reactions"]
    assert {k: reactions["lift_stall"]["expected"][k] for k in XFAIL_KEYS} == {"position_valid_after_stall": False,
                                                                              "position_command_refused_after_clear": True}
    assert "#177" in reactions["lift_stall"]["source"] and "INVALIDATES_POSITION" in reactions["lift_stall"]["source"]


def test_the_stall_reads_the_reported_position_on_the_host_side():
    """Review of cfa353b, point 9: the position after the stall and the clear is the one the host reads (/sil/lift/status, TPDO1
    F_POSITION_VALID), not the emulator's own state."""
    for name in ("lift_stall", "lift_hall_supply"):
        text = ast.unparse(lift_function(name))
        assert "_host_position(rig)" in text, name
        assert "rig.get(emulator)['position_mm']" not in text and "state['position_mm']" not in text, name


# ------------------------------------------------------------------ the Hall count against the Gazebo travel, the stall travel and the windows
def test_the_count_against_the_gazebo_travel():
    one_stop = 175.0 / ls.MM_PER_HALL
    assert ls.count_minus_travel(100, 100 + round(one_stop), 0.0, 0.175) == pytest.approx(0.0, abs=0.5)
    assert ls.count_minus_travel(100, 100 + round(one_stop) - 26, 0.0, 0.175) == pytest.approx(-26.0, abs=0.5), "5.4 mm lost shows"
    assert ls.COUNT_VS_TRAVEL_TOLERANCE * ls.MM_PER_HALL < ls.stall_travel_mm(), "the gate is tighter than one stall's loss"


def test_the_stall_travel_is_speed_times_stall_time():
    assert ls.stall_travel_mm() == pytest.approx(5.4)
    assert ls.FULL_SPEED_MM_S == 18.0 and ls.STALL_MS == 300


def test_the_no_resume_window_follows_the_permit_timing():
    assert ls.no_resume_window_s(200, 50, 0.003) == pytest.approx(6 * 0.25 + 3.0 / 18.0)
    assert ls.no_resume_window_s(400, 50, 0.003) > ls.no_resume_window_s(200, 50, 0.003)
    assert ls.no_resume_window_s(200, 50, 0.003) > 0.2 + 0.05
    with pytest.raises(ValueError):
        ls.no_resume_window_s(0, 50, 0.003)


def test_the_lift_scenarios_use_the_window_and_record_the_halt():
    for name in LIFT_SCENARIOS:
        text = ast.unparse(lift_function(name))
        assert "watch.window(window," in text and "_halt_after(" in text, name
        assert "rig.sleep_sim(window)" not in text, f"{name}: a no-motion window read only at its two ends (review of 95e0f0f)"
        assert not re.search(r"rig\.sleep_sim\((1\.5|2\.0)\)", text), f"{name}: a fixed no-resume window is left"


def test_every_no_motion_check_reads_the_watch_and_every_command_answer_is_required():
    """A move that goes and comes back inside a window counts (_LiftWatch). A command whose answer a check reads is sent with
    _lift_answer, which waits for the CTL-017's answer to that very command, and a missing answer fails the run."""
    for name in LIFT_SCENARIOS:
        function = lift_function(name)
        motion_rows = 0
        for node in ast.walk(function):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "checked"
                    and node.args and isinstance(node.args[0], ast.Constant)):
                key = node.args[0].value
                if re.search(r"(moves|moved|homing_started)", key):
                    motion_rows += 1
                    assert "watch." in ast.unparse(node.args[1]), f"{name}: {key} is not read from the lift watch"
        assert motion_rows, name
        text = ast.unparse(function)
        assert "rig.lift_command(0)" not in text and "rig.lift_command(LIFT_CLEAR_FAULT)" not in text, name
        assert "a value-only wait is safe" not in text, name
    stall = ast.unparse(lift_function("lift_stall"))
    assert "log.require(result is not None, 'stall: the CTL-017 did not answer the position command after the clear" in stall
    assert "refused or accepted" in stall
    helpers = {node.name: node for node in ast.parse(source("openamrobot_build1_scene", "scenarios.py")).body
               if isinstance(node, (ast.FunctionDef, ast.ClassDef))}
    answer = ast.unparse(helpers["_lift_answer"])
    assert answer.count("_status_frame(") == 1 and "rig.wait(" not in answer, "one 3 s budget for the answer, one matched frame"
    assert "f['seq'] == seq and f['last_seq'] == seq" in answer and "seq = before + 1 & 255" in answer
    window = ast.unparse(helpers["_LiftWatch"])
    assert "log.require(elapsed >= sim_s" in window, "a window that did not elapse in Gazebo time must fail the run"
    for name in LIFT_SCENARIOS:
        assert "watch.window(window, " in ast.unparse(lift_function(name))
        assert re.search(r"watch\.window\(window, [^)]*, log\)", ast.unparse(lift_function(name))), name
    supply = ast.unparse(lift_function("lift_hall_supply"))
    assert "after = _clear_frame(" in supply and "after = rig.get(status)" not in supply
    clear = ast.unparse(helpers["_clear_frame"])
    assert "answer['cmd_result'] != LIFT_R_OK" in clear and "log.require(False" in clear, "the clear's own OK, or the run fails"
    assert "rig.lift_truth_topic()" in window and "rig.lift_reading_counts(topic)" in window and "LIFT_READING_GAP_MAX_S" in window, \
        "fresh, finite lift readings"
    assert "LIFT_STATE_TOPICS" in window and "LIFT_STATE_GAP_MAX_S" in window and "bad == 0" in window, "fresh state, no NaN reading"
    assert "rig.usable_state_count(t)" in window and "rig.count(t)" not in window, "only messages with a usable state count"
    assert "math.isfinite(self.start_m)" in window, "a finite start for the travel check"
    stall = ast.unparse(lift_function("lift_stall"))
    assert "rig.injection_count('stall')" in stall and "rig.injection_count('stall-clear')" in stall
    for name in LIFT_SCENARIOS:
        assert any(ast.unparse(d) == "_lift_scenario" for d in lift_function(name).decorator_list), name
    assert "finally:" in ast.unparse(helpers["_lift_scenario"]) and "_lift_exit(" in ast.unparse(helpers["_lift_scenario"])
    exit_ = ast.unparse(helpers["_lift_exit"])
    assert "rig.lift_command(LIFT_STOP_COMMAND)" in exit_ and "rig.lift_permit(False)" in exit_
    assert "/sil/lift/status" not in exit_ and "_lift_answer" not in exit_, "the exit acts without the host status"
    assert "f['seq'] == move_seq and f['last_seq'] == move_seq" in stall and "LIFT_F_MOVING" in stall, "the drive of that MOVE"
    assert "not rig.get(status)['inputs'] & LIFT_IN_HALL_SUPPLY" in supply
    assert "f['last_seq'] == clear_seq" in ast.unparse(helpers["_clear_frame"])
    assert "stop_from_hall(" in ast.unparse(lift_function("lift_faults"))
    assert "count_minus_travel(" in ast.unparse(lift_function("lift_faults"))


class _Model:
    MM_PER_HALL, SENSOR_POS_MM, FULL_SPEED_MM_S = 0.2092, [5.0, 180.0, 355.0], 18.0
    OD_V1 = [(0x2101, 19, "stall_ms", "UNSIGNED16", "rw", False, 300)]


def test_the_model_check_names_each_difference():
    assert ls.model_mismatches(_Model) == []
    other = type("Other", (_Model,), {"MM_PER_HALL": 0.25, "OD_V1": [(0x2101, 19, "stall_ms", "UNSIGNED16", "rw", False, 250)]})
    differs = ls.model_mismatches(other)
    assert len(differs) == 2 and differs[0].startswith("MM_PER_HALL") and differs[1].startswith("stall_ms")


def test_the_table_is_the_installed_model():
    pytest.importorskip("can", reason="openamrobot_sil's CAN modules need python-can; runs in the Build 1 scene CI")  # tracking: openAMRobot/openamr-upperbody-sw#16
    sil = pytest.importorskip("openamrobot_sil.can_sil", reason="openamrobot_sil is checked out in the Build 1 scene CI")  # tracking: openAMRobot/openamr-upperbody-sw#16
    assert ls.model_mismatches(sil.ctl017_emulator) == []
