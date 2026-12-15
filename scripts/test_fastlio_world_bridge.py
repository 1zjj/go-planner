#!/usr/bin/env python3
"""Unit tests for FastLioWorldBridge.plausible timestamp & fault-latching logic."""
import importlib.util
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import numpy as np

BRIDGE_PATH = (
    Path(__file__).resolve().parent.parent
    / "src"
    / "go_planner_sim_assets"
    / "scripts"
    / "fastlio_world_bridge.py"
)


class _FakeStamp:
    def __init__(self, sec: float):
        self._sec = float(sec)

    def __sub__(self, other):
        return _FakeDuration(self._sec - other._sec)


class _FakeDuration:
    def __init__(self, sec: float):
        self._sec = float(sec)

    def to_sec(self) -> float:
        return self._sec


def _load_bridge_module():
    # Ensure ROS python packages are importable when run under system python3.
    for p in (
        "/opt/ros/noetic/lib/python3/dist-packages",
        "/home/roy/go_planner/devel/lib/python3/dist-packages",
    ):
        if p not in sys.path and Path(p).is_dir():
            sys.path.append(p)
    spec = importlib.util.spec_from_file_location("fastlio_world_bridge_under_test", BRIDGE_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _make_bridge(mod):
    # Construct without touching a live ROS master.
    bridge = mod.FastLioWorldBridge.__new__(mod.FastLioWorldBridge)
    bridge.maximum_vertical_speed = 1.0
    bridge.maximum_vertical_jump = 0.08
    bridge.maximum_vertical_excursion = 3.5
    bridge.last_local_position = None
    bridge.last_odom_stamp = None
    bridge.initial_local_z = None
    bridge.estimator_healthy = True
    bridge.ready_pub = MagicMock()
    return bridge


class FastLioWorldBridgePlausibleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mod = _load_bridge_module()

    def test_duplicate_and_out_of_order_stamps_are_dropped_without_latching_fault(self):
        b = _make_bridge(self.mod)
        # Seed initial valid frame at t=10.0 s.
        self.assertTrue(b.plausible(np.array([0.0, 0.0, 0.0]), _FakeStamp(10.0), 0.0))
        self.assertTrue(b.estimator_healthy)

        with patch.object(self.mod.rospy, "logwarn_throttle") as mock_warn:
            # Duplicate timestamp (dt == 0.0 s): drop frame, DO NOT latch fault!
            self.assertFalse(b.plausible(np.array([0.0, 0.0, 0.0]), _FakeStamp(10.0), 0.0))
            self.assertTrue(b.estimator_healthy)
            b.ready_pub.publish.assert_not_called()

            # Out-of-order timestamp (dt < 0.0 s): drop frame, DO NOT latch fault!
            self.assertFalse(b.plausible(np.array([0.0, 0.0, 0.0]), _FakeStamp(9.95), 0.0))
            self.assertTrue(b.estimator_healthy)
            b.ready_pub.publish.assert_not_called()
            self.assertEqual(mock_warn.call_count, 2)

        # Next valid forward frame resumes seamlessly.
        self.assertTrue(b.plausible(np.array([0.02, 0.0, 0.005]), _FakeStamp(10.1), 0.05))
        self.assertTrue(b.estimator_healthy)

    def test_real_vertical_jump_large_gap_and_nan_still_latch_fault(self):
        # 1. Real vertical jump (dz = 0.50 m > allowed = 0.08 + 1.0 * 0.1 = 0.18 m).
        b1 = _make_bridge(self.mod)
        self.assertTrue(b1.plausible(np.array([0.0, 0.0, 0.0]), _FakeStamp(10.0), 0.0))
        self.assertFalse(b1.plausible(np.array([0.0, 0.0, 0.50]), _FakeStamp(10.1), 0.0))
        self.assertFalse(b1.estimator_healthy)
        self.assertEqual(b1.ready_pub.publish.call_count, 1)

        # 2. Large time gap (dt = 1.5 s > 1.0 s).
        b2 = _make_bridge(self.mod)
        self.assertTrue(b2.plausible(np.array([0.0, 0.0, 0.0]), _FakeStamp(10.0), 0.0))
        self.assertFalse(b2.plausible(np.array([0.0, 0.0, 0.0]), _FakeStamp(11.5), 0.0))
        self.assertFalse(b2.estimator_healthy)

        # 3. Non-finite position (NaN).
        b3 = _make_bridge(self.mod)
        self.assertFalse(b3.plausible(np.array([0.0, np.nan, 0.0]), _FakeStamp(10.0), 0.0))
        self.assertFalse(b3.estimator_healthy)


if __name__ == "__main__":
    unittest.main()
