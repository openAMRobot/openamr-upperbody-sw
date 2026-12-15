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


XFAIL_KEYS = {"position_valid_after_stall"}     # rows the pinned model does not meet yet, each with log.expected_failure and its issue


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
    pytest.importorskip("rclpy", reason="rig.py imports rclpy; runs in the Build 1 scene CI")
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
