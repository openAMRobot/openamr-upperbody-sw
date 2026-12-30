# SPDX-License-Identifier: MIT
"""The Baseline 1 recorders: the bag holds what the phase table is computed from, candump covers every virtual CAN
bus of setup_vcan_all.sh, and the trace carries localization next to odometry. No ROS import."""
import os
import re
import subprocess
import sys
import types

import pytest

from openamrobot_build1_scene import baseline1_gates as gates
from openamrobot_build1_scene import baseline1_phases as phases
from openamrobot_build1_scene import baseline1_record as record
from openamrobot_build1_scene import single_writer_live

HERE = os.path.dirname(os.path.abspath(__file__))


def test_the_bag_records_ground_truth_odometry_localization_commands_and_device_states():
    for topic in ("/build1/ground_truth/odom", "/odom", "/tf", "/amcl_pose", "/cmd_vel", "/cmd_vel_nav",
                  "/sil/drive/emulator_state", "/sil/lift/emulator_state", "/sil/fw/status", "/build1/rtf_stats",
                  "/build1/ground_truth/item/pose", "/arm/joint_states"):
        assert topic in record.BAG_TOPICS, topic
    assert re.fullmatch(record.BAG_REGEX, "/left_arm_controller/controller_state")


def test_candump_covers_every_virtual_can_bus_the_setup_script_creates():
    with open(os.path.join(HERE, "..", "scripts", "setup_vcan_all.sh"), encoding="utf-8") as f:
        created = set(re.findall(r"vcan_[a-z_]+", f.read())) - {"vcan_all"}
    assert created == set(record.VCAN)


def test_the_trace_table_has_the_localization_and_heading_columns():
    trace = [{"sim": float(t), "wall": float(t), "phase": "nav_to_station", "x": 0.0, "y": 0.0, "yaw": 0.0, "v": 0.0,
              "w": 0.0, "odom_err": 0.01, "odom_yaw_err": 0.002, "map_err": 0.02, "lift": 0.0, "item_z": 0.9,
              "rtf": 0.5} for t in range(3)]
    header = phases.trace_table(trace, every_sim_s=1.0)[0].split()
    assert "odom_yaw_err" in header and "map_err" in header
    summary = phases.trace_summary(trace, [{"phase": "nav_to_station"}])
    assert summary[0].count("|") == summary[1].count("|")
    assert summary[1].split(" | ")[-2] == "0.02"


# ------------------------------------------------------------------ a run without contact messages (#190)
GZ_INFO = """Publishers [Address, Message Type]:
  tcp://172.17.0.2:41001, gz.msgs.Contacts
Subscribers [Address, Message Type]:
  tcp://172.17.0.2:41002, gz.msgs.Contacts
  tcp://172.17.0.2:41003, gz.msgs.Contacts
"""


@pytest.fixture
def contact_log(monkeypatch):
    """A ContactLog with its sensors on, on a node whose ROS contact topics have one publisher and one subscriber."""
    messages = types.ModuleType("ros_gz_interfaces.msg")
    messages.Contacts = object
    monkeypatch.setitem(sys.modules, "ros_gz_interfaces", types.ModuleType("ros_gz_interfaces"))
    monkeypatch.setitem(sys.modules, "ros_gz_interfaces.msg", messages)
    monkeypatch.setenv("BUILD1_CONTACT_SENSORS", "1")
    node = types.SimpleNamespace(create_subscription=lambda *_args: None, count_publishers=lambda _topic: 1,
                                 count_subscribers=lambda _topic: 1)
    events = []
    log = record.ContactLog(types.SimpleNamespace(node=node, sim_time=lambda: 1.0), types.SimpleNamespace(event=events.append))
    log.events = events
    return log


def gz_answers(monkeypatch, answer):
    def run(command, **_kwargs):
        if isinstance(answer, Exception):
            raise answer
        return types.SimpleNamespace(stdout=answer, stderr="")
    monkeypatch.setattr(single_writer_live.shutil, "which", lambda _name: "/usr/bin/gz")
    monkeypatch.setattr(single_writer_live.subprocess, "run", run)


def test_gz_endpoint_counts_reads_both_sections(monkeypatch):
    gz_answers(monkeypatch, GZ_INFO)
    assert single_writer_live.gz_endpoint_counts(["/t"]) == {"/t": (1, 2)}
    assert single_writer_live.gz_publisher_counts(["/t"]) == {"/t": 1}
    gz_answers(monkeypatch, "No publishers on topic [/t]\n")
    assert single_writer_live.gz_endpoint_counts(["/t"]) == {"/t": (0, None)}


def test_a_run_without_contact_messages_records_both_sides_of_the_bridge(monkeypatch, contact_log):
    gz_answers(monkeypatch, "No publishers on topic\nSubscribers [Address, Message Type]:\n  tcp://1.2.3.4:5, gz.msgs.Contacts\n")
    found = contact_log.record([])
    assert set(found["endpoints"]) == set(found["sensor_links"])
    assert all(e == {"gz_publishers": 0, "gz_subscribers": 1, "ros_publishers": 1, "ros_subscribers": 1}
               for e in found["endpoints"].values())
    total = len(found["sensor_links"])
    summary = f"gz_publishers on 0 of {total}, gz_subscribers on {total} of {total}"
    problems = gates.contacts({"contacts": found}, gates.load())
    assert len(problems) == 1 and "0 contact messages received" in problems[0] and summary in problems[0]
    assert summary in contact_log.events[-1]


def test_a_failing_gz_command_leaves_the_ros_counts_and_the_record(monkeypatch, contact_log):
    gz_answers(monkeypatch, subprocess.TimeoutExpired("gz", 60))
    found = contact_log.record([])
    assert all(e["gz_publishers"] is None and e["ros_publishers"] == 1 for e in found["endpoints"].values())
    assert "gz_publishers not read" in gates.contacts({"contacts": found}, gates.load())[0]


def test_a_run_with_contact_messages_reads_no_endpoints(monkeypatch, contact_log):
    gz_answers(monkeypatch, AssertionError("gz must not be called"))
    contact_log._on("world_item", types.SimpleNamespace(contacts=[]))
    assert "endpoints" not in contact_log.record([])
