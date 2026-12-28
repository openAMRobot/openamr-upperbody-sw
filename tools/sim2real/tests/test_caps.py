# SPDX-License-Identifier: MIT
"""Speed caps clamp down, keep the sign, record the clamp, and refuse non-finite or non-positive requests."""
import math

import pytest

import common


def test_base_twist_is_clamped_to_the_caps_with_sign_kept():
    log = common.CapLog()
    assert common.cap_base_twist(0.5, -2.0, log) == (0.2, -0.5)
    assert common.cap_base_twist(-0.3, 0.1, log) == (-0.2, 0.1)
    assert [e["what"] for e in log.events] == ["base linear.x m/s", "base angular.z rad/s", "base linear.x m/s"]


def test_requests_inside_the_caps_are_unchanged_and_not_logged():
    log = common.CapLog()
    assert common.cap_base_twist(0.2, 0.5, log) == (0.2, 0.5)
    assert common.cap_velocity_scaling(0.05, log) == 0.05
    assert common.cap_gripper_effort(5.0, log) == 5.0
    assert log.events == []


def test_scaling_and_effort_are_clamped():
    log = common.CapLog()
    assert common.cap_velocity_scaling(1.0, log) == 0.1
    assert common.cap_gripper_effort(40.0, log) == 5.0
    assert len(log.events) == 2


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_non_finite_requests_are_refused_not_clamped(bad):
    with pytest.raises(ValueError):
        common.cap_base_twist(bad, 0.0)
    with pytest.raises(ValueError):
        common.cap_gripper_effort(bad)


@pytest.mark.parametrize("bad", [0.0, -0.1])
def test_non_positive_scaling_and_effort_are_refused(bad):
    with pytest.raises(ValueError):
        common.cap_velocity_scaling(bad)
    with pytest.raises(ValueError):
        common.cap_gripper_effort(bad)


def test_caps_are_the_protocol_values():
    assert (common.BASE_MAX_LINEAR_MPS, common.BASE_MAX_ANGULAR_RADPS, common.ARM_MAX_VELOCITY_SCALING, common.GRIPPER_MAX_EFFORT) == (0.2, 0.5, 0.1, 5.0)


def test_segment_duration_uses_the_slowest_joint():
    assert common.segment_duration([0, 0], [1.5, 0.1], [3.0, 0.5], 0.1) == pytest.approx(5.0)


def test_robot_target_requires_the_robot_only_names_and_an_operator():
    p = common.base_parser("x", robot_required=[("--cmd-vel-topic", "t")])
    with pytest.raises(SystemExit):
        common.parse(p, ["--target", "robot"])
    with pytest.raises(SystemExit):
        common.parse(p, ["--target", "robot", "--cmd-vel-topic", "/x"])
    a = common.parse(p, ["--target", "robot", "--cmd-vel-topic", "/x", "--operator", "op"])
    assert a.cmd_vel_topic == "/x"
    assert common.parse(p, ["--target", "sim"]).cmd_vel_topic is None


def test_operator_must_type_yes_on_robot_only():
    class A:
        target, operator = "robot", "op"
    assert common.confirm(A, "move", ask=lambda _: "yes")
    with pytest.raises(SystemExit):
        common.confirm(A, "move", ask=lambda _: "y")
    A.target = "sim"
    assert common.confirm(A, "move", ask=lambda _: pytest.fail("sim must not ask"))


def test_floor_turn_angle():
    w = 0.58
    assert common.floor_turn_angle((0, 0), (0, -w), (0, 0), (w, 0)) == pytest.approx(math.pi / 2)
    assert abs(common.floor_turn_angle((0, 0), (0, -w), (1, 1), (1, 1 + w))) == pytest.approx(math.pi)


def test_gz_pose_parser_reads_pose_not_inertial_pose():
    text = ("  - Inertial Pose [ XYZ (m) ] [ RPY (rad) ]:\n    [9 9 9]\n    [9 9 9]\n"
            "  - Pose [ XYZ (m) ] [ RPY (rad) ]:\n    [1.5 -0.25 0.1]\n    [0 0 1.2]\n")
    assert common.parse_gz_pose(text) == ([1.5, -0.25, 0.1], [0.0, 0.0, 1.2])


def test_gravity_torque_of_a_point_mass_on_a_horizontal_link():
    urdf = """<robot name="r"><link name="w"/><link name="a"><inertial><origin xyz="0.5 0 0"/><mass value="2"/>
      <inertia ixx="0" iyy="0" izz="0" ixy="0" ixz="0" iyz="0"/></inertial></link>
      <joint name="j" type="revolute"><parent link="w"/><child link="a"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""
    joints, links = common.load_urdf_joints(urdf)
    tau = common.gravity_torques(joints, links, {"j": 0.0}, "w", ["j"])["j"]
    # mass 2 kg at 0.5 m along x, axis +y: gravity's torque about +y is +2*9.80665*0.5, so the joint must supply minus that
    assert tau == pytest.approx(-2 * 9.80665 * 0.5)


# ---- review of #103 by the platform-sw code owners (11 Dec 2026): base topic, forward-only T2, base-only mode ----
import pytest as _pytest


def _base_parser():
    p = common.base_parser("x", robot_required=[("--cmd-vel-topic", "t"), ("--odom-topic", "o"), ("--odom-unfiltered-topic", "u")])
    common.add_base_only(p)
    return p


ROBOT = ["--target", "robot", "--operator", "op", "--odom-topic", "/odom", "--odom-unfiltered-topic", "/odom/unfiltered"]


@_pytest.mark.parametrize("topic", ["/cmd_vel", "cmd_vel", "/cmd_vel/", "/robot1/cmd_vel"])
def test_the_robot_refuses_the_final_cmd_vel(topic, capsys):
    with _pytest.raises(SystemExit):
        common.parse(_base_parser(), ROBOT + ["--cmd-vel-topic", topic])
    err = capsys.readouterr().err
    assert "last topic" in err and common.ROBOT_PROPOSED_BASE_INPUT in err


@_pytest.mark.parametrize("topic", ["/cmd_vel_joy", "/cmd_vel_smoothed"])
def test_the_robot_accepts_other_base_inputs(topic):
    assert common.parse(_base_parser(), ROBOT + ["--cmd-vel-topic", topic]).cmd_vel_topic == topic


def test_sim_keeps_cmd_vel_and_robot_needs_both_odometry_topics(capsys):
    assert common.parse(_base_parser(), ["--target", "sim"]).cmd_vel_topic is None   # the script then uses common.SIM_CMD_VEL
    assert common.SIM_CMD_VEL == "/cmd_vel"
    with _pytest.raises(SystemExit):
        common.parse(_base_parser(), ["--target", "robot", "--operator", "op", "--cmd-vel-topic", "/cmd_vel_joy", "--odom-topic", "/odom"])
    assert "--odom-unfiltered-topic" in capsys.readouterr().err


def test_base_only_is_refused_in_sim():
    with _pytest.raises(SystemExit):
        common.parse(_base_parser(), ["--target", "sim", "--base-only"])
    assert common.parse(_base_parser(), ROBOT + ["--cmd-vel-topic", "/cmd_vel_joy", "--base-only"]).base_only is True


def test_t2_legs_are_forward_only():
    import t2_base_straight
    plan = t2_base_straight.legs_plan(2)
    assert [n for n, _ in plan] == ["forward_1", "forward_2"] and all(sign > 0 for _, sign in plan)
    with _pytest.raises(ValueError):
        t2_base_straight.legs_plan(0)
