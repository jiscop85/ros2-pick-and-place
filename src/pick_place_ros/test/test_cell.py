"""Runs the complete system: simulated cell, perception and task as separate processes, connected only by ROS.

The result is judged by the true positions of the parts, not by what the task reports.
"""
import math
import time
import unittest

import launch
import launch_testing
import pytest
import rclpy
from launch_ros.actions import Node
from pick_place_msgs.msg import PartArray, TaskReport
from rclpy.qos import DurabilityPolicy, QoSProfile

PLACES = {1: (0.36, 0.28), 2: (0.48, 0.28), 3: (0.60, 0.28)}


@pytest.mark.launch_test
@launch_testing.parametrize("faults, camera", [(0.0, False), (0.1, False), (0.0, True), (0.1, True)])
def generate_test_description(faults, camera):
    names = ("wrong_detection", "missed_detection", "slip", "aborted_motion")
    seen = [Node(package="pick_place_ros", executable="perception_node", output="screen",
                 parameters=[{"use_sim_time": True}])] if camera else []
    return launch.LaunchDescription([
        *seen,
        Node(package="pick_place_ros", executable="sim_node", output="screen",
             parameters=[{"speed": 4.0, "seed": 3, "camera": camera, **dict.fromkeys(names, faults)}]),
        Node(package="pick_place_ros", executable="task_node", output="screen",
             parameters=[{"use_sim_time": True, "seed": 3}]),
        launch_testing.actions.ReadyToTest(),
    ])


class TestCell(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.node = rclpy.create_node("test_cell")
        self.report, self.parts = None, None
        once = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(TaskReport, "task_report", lambda m: setattr(self, "report", m), once)
        self.node.create_subscription(PartArray, "true_parts", lambda m: setattr(self, "parts", m.parts), 10)

    def tearDown(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def test_every_part_reaches_its_place(self, faults, camera):
        end = time.monotonic() + 180
        while self.report is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertIsNotNone(self.report, "the task did not finish")
        self.parts = None
        while self.parts is None and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        failures = [f"{e.step}: {e.reason}" for e in self.report.events if not e.ok]
        self.assertTrue(self.report.success, failures)
        for p in self.parts:
            x, y = PLACES[p.id]
            self.assertLess(math.hypot(p.pose.position.x - x, p.pose.position.y - y), 0.02)
        if faults == 0 and not camera:
            self.assertEqual(failures, [])
        elif faults > 0:
            self.assertGreater(len(failures), 0, "no fault happened, the test shows nothing")
            self.assertTrue(all(e.reason for e in self.report.events if not e.ok))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_no_crash(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, 1, -2])
