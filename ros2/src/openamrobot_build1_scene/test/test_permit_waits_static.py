# SPDX-License-Identifier: MIT
"""No mission or scenario step reads permit_fresh from the cached emulator state (review of #94, 20 Nov 2026).

stop_authorize in baseline1.py and scenarios.py (scn02's withdraw and grant, scn05's grant and fresh-again) waited on
rig.get(emulator)["permit_fresh"], which can be older than the change they wait for; they passed by timing, as
lift_move did before #94. They now use Rig.wait_permit_state / wait_permit_fresh_after_grant, which read only the second
state after the call. Pure Python: no ROS import.
"""
import ast
import os

PACKAGE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _source(name):
    with open(os.path.join(PACKAGE, "openamrobot_build1_scene", name), encoding="utf-8") as f:
        return f.read()


def _cached_reads(text):
    """Lambdas passed to rig.wait that read ['permit_fresh'] from rig.get(...)."""
    found = []
    for node in ast.walk(ast.parse(text)):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "wait":
            for arg in node.args:
                if isinstance(arg, ast.Lambda) and "permit_fresh" in ast.unparse(arg):
                    found.append(node.lineno)
    return found


def _calls(text, name):
    return [n for n in ast.walk(ast.parse(text)) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
            and n.func.attr == name]


def test_no_cached_permit_fresh_wait_in_the_mission_or_the_scenarios():
    for name in ("baseline1.py", "scenarios.py"):
        assert _cached_reads(_source(name)) == [], name


def test_every_permit_change_in_those_steps_is_followed_by_the_after_call_wait():
    baseline1, scenarios = _source("baseline1.py"), _source("scenarios.py")
    assert len(_calls(baseline1, "wait_permit_state")) == 1 and len(_calls(baseline1, "wait_permit_fresh_after_grant")) == 1
    older = _without_lift_faults(scenarios)         # scn02 and scn05 as before RC2-D03; scn18 is checked statement by statement below
    assert len(_calls(older, "wait_permit_state")) == 2 and len(_calls(older, "wait_permit_fresh_after_grant")) == 2
    rig = _source("rig.py")
    assert "self.count(emulator) >= after + 2" in rig and "def wait_permit_state(" in rig


LIFT_FAULT_FUNCTIONS = ("lift_faults", "lift_stall", "lift_hall_supply", "_lift_under_way", "_lift_back_to_l1000",
                        "_lift_scenario", "_lift_exit")


def _without_lift_faults(text):
    tree = ast.parse(text)
    tree.body = [n for n in tree.body if not (isinstance(n, ast.FunctionDef) and n.name in LIFT_FAULT_FUNCTIONS)]
    return ast.unparse(tree)


def _changes_the_permit(statement):
    text = ast.unparse(statement)
    return "rig.lift_permit(" in text or "publish('permit_silent'" in text


def test_every_permit_change_of_the_lift_fault_scenario_is_followed_within_two_statements_by_the_after_call_wait():
    tree = ast.parse(_source("scenarios.py"))
    functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in LIFT_FAULT_FUNCTIONS]
    assert {f.name for f in functions} == set(LIFT_FAULT_FUNCTIONS)
    changes = 0
    for function in functions:
        for node in ast.walk(function):
            body = getattr(node, "body", None)
            if not isinstance(body, list) or not all(isinstance(b, ast.stmt) for b in body):
                continue
            for i, statement in enumerate(body):
                if isinstance(statement, (ast.If, ast.For, ast.With, ast.FunctionDef, ast.Try)) or not _changes_the_permit(statement):
                    continue
                changes += 1
                following = " ".join(ast.unparse(s) for s in body[i + 1:i + 3])
                assert "wait_permit_state(" in following or "wait_permit_fresh_after_grant(" in following, \
                    f"{function.name} line {statement.lineno}: a permit change without the wait that reads only states after it"
    assert changes >= 10, "the check found too few permit changes: it no longer reads the scenario"


WAITS = ("wait", "wait_permit_state", "wait_permit_fresh_after_grant", "_halt_after")


def _call_name(call):
    return call.func.attr if isinstance(call.func, ast.Attribute) else getattr(call.func, "id", None)


def test_no_wait_result_of_the_lift_fault_scenarios_is_discarded():
    """A wait whose result is thrown away lets a later window start from an unknown state (review of cfa353b, Evans,
    14 Dec 2026, point 2). Every wait in these functions is assigned, compared or passed to log.require."""
    tree = ast.parse(_source("scenarios.py"))
    functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in LIFT_FAULT_FUNCTIONS]
    discarded = [f"{function.name} line {node.lineno}" for function in functions for node in ast.walk(function)
                 if isinstance(node, ast.Expr) and isinstance(node.value, ast.Call) and _call_name(node.value) in WAITS]
    assert discarded == [], f"wait results thrown away: {discarded}"


def test_the_discarded_wait_check_sees_a_discarded_wait():
    text = "def lift_faults(rig, log):\n    rig.lift_permit(True)\n    rig.wait_permit_fresh_after_grant(3.0)\n    _halt_after(rig, log, 'x', 0.0, 0.0)\n"
    body = ast.parse(text).body[0].body
    assert all(isinstance(node, ast.Expr) and _call_name(node.value) in WAITS for node in body[1:])
