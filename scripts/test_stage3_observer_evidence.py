#!/usr/bin/env python3
"""ROS-free regression tests for observer evidence attribution."""
import argparse
import unittest

from stage3_closed_loop_check import classify_first_stop_cause, run_passed


def states(reason_fn, speed_fn=lambda time: 0.):
    return [{"t":i*.02,"fields":{"reason":reason_fn(i*.02),"speed":speed_fn(i*.02)}}
            for i in range(51)]


class StopCauseTest(unittest.TestCase):
    def test_soft_then_candidate_stale_is_not_raw_braking(self):
        evidence = states(lambda t:"raw_cloud_slowdown_force_replan" if t<.4 else
                          "hold_candidate_stale_or_missing")
        result = classify_first_stop_cause(evidence,.1,.5,.9)
        self.assertFalse(result["raw_triggered_sustained_stop_verified"])
        self.assertEqual(result["first_sustained_stop_reason"],"hold_candidate_stale_or_missing")
        self.assertAlmostEqual(result["first_sustained_stop_reason_since_t"],.4)

    def test_continuous_raw_hard_stop_and_measured_stop_is_credited(self):
        evidence = states(lambda t:"tracking_discrete_candidate" if t<.4 else
                          "raw_cloud_below_clearance_force_replan")
        result = classify_first_stop_cause(evidence,.4,.5,.9)
        self.assertTrue(result["raw_triggered_sustained_stop_verified"])

    def test_single_tick_unsettled_then_resume_does_not_count(self):
        evidence = states(lambda t:"raw_cloud_scaling_unsettled_force_replan" if .1<=t<.12 else
                          "tracking_discrete_candidate")
        result = classify_first_stop_cause(evidence,.1,.5,.9)
        self.assertFalse(result["raw_triggered_sustained_stop_verified"])

    def test_non_raw_hold_interrupting_confirmation_does_not_count(self):
        evidence = states(lambda t:"raw_cloud_below_clearance_force_replan" if t<.7 else
                          "hold_cloud_stale")
        result = classify_first_stop_cause(evidence,.1,.5,.9)
        self.assertFalse(result["raw_triggered_sustained_stop_verified"])

    def test_missing_state_or_nonzero_command_is_not_verified(self):
        evidence = states(lambda t:"raw_cloud_below_clearance_force_replan")
        evidence = [s for s in evidence if not .6<s["t"]<.8]
        self.assertFalse(classify_first_stop_cause(evidence,.1,.5,.9)["raw_triggered_sustained_stop_verified"])
        evidence = states(lambda t:"raw_cloud_slowdown_force_replan",lambda t:.05)
        self.assertFalse(classify_first_stop_cause(evidence,.1,.5,.9)["raw_triggered_sustained_stop_verified"])

    def test_dynamic_acceptance_requires_raw_stop_attribution(self):
        data = {"arrived":True,"zero_truth_audit":{"passed":True},
            "original_status_and_diff_unchanged":True,
            "collision_evaluation":{"sampled_zero_overlap":True,"samples":20,"evaluated_sample_fraction":1.},
            "summary":{"dynamic_injection_tracking_match":{"passed":True},
                "raw_cloud_obstacle_force_replan_seen":True,"moving_before_obstacle_brake":True,
                "first_brake_to_low_speed_s":.5,"raw_triggered_sustained_stop_verified":False}}
        self.assertFalse(run_passed(data,argparse.Namespace(dynamic=True)))
        data["summary"]["raw_triggered_sustained_stop_verified"] = True
        self.assertTrue(run_passed(data,argparse.Namespace(dynamic=True)))


if __name__=="__main__":unittest.main()
