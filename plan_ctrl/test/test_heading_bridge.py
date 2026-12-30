#!/usr/bin/env python3
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import rospy
from geometry_msgs.msg import PoseArray, PoseStamped

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'script'))
import heading_bridge as bridge


class HeadingTest(unittest.TestCase):
    def test_direction_wrap_and_clamp(self):
        for target, actual, expected in [(30, 20, -10), (-30, 0, 30), (179, -179, 2),
                                         (-179, 179, -2), (100, 0, -45), (4.8, 0, -4)]:
            self.assertEqual(bridge.wire_angle(math.radians(target), math.radians(actual)), expected)
        self.assertEqual(bridge.frame(-10), bytes.fromhex('43 01 FF F6'))
        self.assertEqual(bridge.frame(0), bytes.fromhex('43 01 00 00'))

    @patch('heading_bridge.rospy.get_time', return_value=10.)
    @patch('heading_bridge.time.monotonic', return_value=1.)
    def test_watchdog_and_revoke(self, wall, clock):
        state = bridge.Guidance()
        pose = PoseStamped()
        pose.header.frame_id = 'world'
        pose.header.stamp = rospy.Time.from_sec(10.)
        pose.pose.orientation.w = 1.
        state.receive(pose)
        cue = PoseArray(header=pose.header, poses=[pose.pose])
        state.receive(cue)
        self.assertEqual(state.command(), (0, False))
        wall.return_value = 1.31
        self.assertEqual(state.command(), (0, True))
        state.receive(cue)
        self.assertEqual(state.command(), (0, False))
        state.receive(PoseArray())
        self.assertEqual(state.command(), (0, True))
        state.receive(cue)
        clock.return_value = 10.4
        self.assertEqual(state.command(), (0, True))
        clock.return_value = 10.
        pose.pose.orientation.w = float('nan')
        state.receive(cue)
        self.assertEqual(state.command(), (0, True))


if __name__ == '__main__':
    unittest.main()
