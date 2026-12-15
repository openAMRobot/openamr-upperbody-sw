# SPDX-License-Identifier: MIT
"""Scenario: the Hall supply lost while the lift moves (RC2-D03).

Headless, the whole launch, its own ROS domain. The numbers go to BUILD1_LOG_DIR/scn20_lift_hall_supply*.json.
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


class TestScn20LiftHallSupply(unittest.TestCase):
    def test_scn20_lift_hall_supply(self):
        build1_harness.run(self, "scn20_lift_hall_supply", "scn20_lift_hall_supply")
