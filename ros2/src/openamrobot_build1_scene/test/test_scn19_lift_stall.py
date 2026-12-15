# SPDX-License-Identifier: MIT
"""Scenario: a stall while the lift moves (RC2-D03).

Headless, the whole launch, its own ROS domain. The numbers go to BUILD1_LOG_DIR/scn19_lift_stall*.json.
Simulation evidence only. BLOCKED is not a pass.
"""
import os
import sys
import unittest

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build1_harness  # noqa: E402


@pytest.mark.launch_test
def generate_test_description():
    return build1_harness.description(sensors="false", nav2="false", moveit="false", driver_rate="100")


class TestScn19LiftStall(unittest.TestCase):
    def test_scn19_lift_stall(self):
        build1_harness.run(self, "scn19_lift_stall", "scn19_lift_stall")
