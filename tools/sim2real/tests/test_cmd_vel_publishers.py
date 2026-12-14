# SPDX-License-Identifier: MIT
"""PB-NAV-01 check: exactly one publisher on /cmd_vel. Parses the text of `ros2 topic info -v`; no ROS needed."""
import check_cmd_vel_publishers as c

ONE = """Type: geometry_msgs/msg/Twist

Publisher count: 1

Node name: collision_monitor
Node namespace: /
Topic type: geometry_msgs/msg/Twist
Endpoint type: PUBLISHER
GID: 01.0f.aa

Subscription count: 1

Node name: gz_bridge
Node namespace: /
Topic type: geometry_msgs/msg/Twist
Endpoint type: SUBSCRIPTION
GID: 01.0f.bb
"""

TWO = ONE.replace("Publisher count: 1", "Publisher count: 2").replace(
    "Subscription count: 1", "Node name: teleop\nNode namespace: /ui\nTopic type: geometry_msgs/msg/Twist\nEndpoint type: PUBLISHER\nGID: 01.0f.cc\n\nSubscription count: 1")
NONE = "Type: geometry_msgs/msg/Twist\n\nPublisher count: 0\n\nSubscription count: 1\n\nNode name: gz_bridge\nNode namespace: /\nEndpoint type: SUBSCRIPTION\n"


def test_one_publisher_passes_and_a_subscriber_is_not_a_publisher():
    s = c.parse_topic_info(ONE)
    assert [p["node"] for p in s["publishers"]] == ["/collision_monitor"] and s["publisher_count_line"] == 1
    assert c.evaluate([s], "/collision_monitor") == ("PASS", [])
    assert c.evaluate([s])[0] == "PASS"


def test_a_second_publisher_fails_and_is_named():
    verdict, reasons = c.evaluate([c.parse_topic_info(TWO)], None)
    assert verdict == "FAIL" and "2 publishers (/collision_monitor, /ui/teleop)" in reasons[0]


def test_no_publisher_fails():
    assert c.evaluate([c.parse_topic_info(NONE)])[0] == "FAIL"


def test_a_publisher_that_comes_and_goes_in_the_window_fails():
    assert c.evaluate([c.parse_topic_info(ONE), c.parse_topic_info(TWO), c.parse_topic_info(ONE)])[0] == "FAIL"


def test_the_expected_node_must_be_the_publisher():
    verdict, reasons = c.evaluate([c.parse_topic_info(ONE)], "/velocity_smoother")
    assert verdict == "FAIL" and "expected /velocity_smoother" in reasons[0]


def test_no_sample_is_an_error_never_a_pass():
    assert c.evaluate([])[0] == "ERROR"
