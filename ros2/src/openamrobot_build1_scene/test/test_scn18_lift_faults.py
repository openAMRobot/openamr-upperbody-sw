# SPDX-License-Identifier: MIT
"""Scenario: the Hall count at the three lift stops and the lift fault cases (RC2-D03).

Headless, the whole launch, its own ROS domain. The numbers go to BUILD1_LOG_DIR/scn18_lift_faults*.json.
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


class TestScn18LiftFaults(unittest.TestCase):
    def test_scn18_lift_faults(self):
        build1_harness.run(self, "scn18_lift_faults", "scn18_lift_faults")
