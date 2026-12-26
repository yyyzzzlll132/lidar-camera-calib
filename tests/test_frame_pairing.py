#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Unit tests for automatic image/point-cloud timestamp pairing."""
import os
import sys
import unittest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from extract_frame import closest_timestamp, select_closest_pair  # noqa: E402


class TestFramePairing(unittest.TestCase):
    def test_closest_pair_can_select_later_image(self):
        # The cloud at 8.9 s is 0.1 s from the image at 9.0 s, not the image
        # at 8.0 s that appeared earlier in the bag.
        pair = select_closest_pair([8.0, 9.0], [8.9])
        self.assertEqual(pair[:2], (9.0, 8.9))
        self.assertAlmostEqual(pair[2], 0.1, places=12)

    def test_closest_pair_handles_cloud_before_first_image(self):
        pair = select_closest_pair([10.0, 10.2], [9.95])
        self.assertEqual(pair[:2], (10.0, 9.95))
        self.assertAlmostEqual(pair[2], 0.05, places=12)

    def test_closest_pair_uses_all_clouds_when_images_are_fewer(self):
        pair = select_closest_pair([5.0, 6.0], [4.5, 5.08, 6.4])
        self.assertEqual(pair[:2], (5.0, 5.08))
        self.assertAlmostEqual(pair[2], 0.08, places=12)

    def test_empty_inputs_return_none(self):
        self.assertIsNone(select_closest_pair([], [1.0]))
        self.assertIsNone(select_closest_pair([1.0], []))
        self.assertIsNone(closest_timestamp([], 1.0))

    def test_closest_timestamp_to_target(self):
        self.assertEqual(closest_timestamp([2.0, 5.0, 9.0], 6.2), 5.0)
        self.assertEqual(closest_timestamp([2.0, 5.0, 9.0], 7.8), 9.0)


if __name__ == "__main__":
    unittest.main()
