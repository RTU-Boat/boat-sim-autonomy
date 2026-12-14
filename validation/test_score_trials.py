import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from score_trials import perception, score, speed_comparison


class ScoringTests(unittest.TestCase):
    def row(self, x, t, v=1, mode="tracking", clearance=1):
        return dict(x=x, z=0, t=t, vx=v, vz=0, min_x=x-.5, max_x=x+.5,
                    left_edge=-.4, right_edge=.4, clearance=clearance,
                    status=mode, port=0, starboard=0)

    def evaluate(self, rows):
        return score(rows, dict(trial="GateSeries", gateX=8, gateHalfWidth=2, currentZ=0))

    def test_gate_and_coast(self):
        rows = [self.row(7, 0), self.row(8, 1), self.row(9, 2, mode="mission_complete"),
                self.row(9.2, 3, 0, "mission_complete"), self.row(9.2, 4, 0, "mission_complete")]
        self.assertTrue(self.evaluate(rows)["crossed_gate"])
        self.assertAlmostEqual(self.evaluate(rows)["stopping_distance_m"], .2)
        rows[1]["right_edge"] = 2.1
        self.assertFalse(self.evaluate(rows)["crossed_gate"])

    def test_buoy_edges_define_opening_when_recorded(self):
        rows = [self.row(7, 0), self.row(8, 1), self.row(9, 2)]
        rows[1].update(opening_min_z=-.3, opening_max_z=1.5)
        self.assertFalse(self.evaluate(rows)["crossed_gate"])

    def test_incomplete_and_wrong_direction(self):
        self.assertFalse(self.evaluate([self.row(7, 0), self.row(8, 1)])["crossed_gate"])
        self.assertFalse(self.evaluate([self.row(9, 0), self.row(8, 1), self.row(7, 2)])["crossed_gate"])

    def test_current_can_prevent_rest(self):
        rows = [self.row(8, 0), self.row(9, 1, .2, "mission_complete")]
        self.assertIsNone(self.evaluate(rows)["stopping_distance_m"])

    def test_camera_distinguishes_misses_from_missing_frames(self):
        target = dict(label="red", bearing_rad=.1, depth_m=5)
        truth = {1:[target], 2:[target], 3:[target]}
        detected = {1:[dict(label="red", bearing_rad=.12, depth_m=4.8)], 2:[]}
        stats = perception(truth, detected)
        self.assertEqual(stats["matches"], 1)
        self.assertEqual(stats["unprocessed_frames"], 1)
        self.assertEqual(stats["missed_targets_in_processed_frames"], 1)
        self.assertAlmostEqual(stats["mean_signed_bearing_error_deg"], math.degrees(.02))
        self.assertAlmostEqual(stats["mean_signed_axial_depth_error_m"], -.2)


    def test_speed_comparison_interpolates_only_overlapping_time(self):
        ref = [self.row(0, 0, 0), self.row(0, 2, 2)]
        observed = [self.row(0, 1, 1), self.row(0, 3, 10)]
        self.assertEqual(speed_comparison(ref, observed), dict(compared_samples=1, speed_rmse_mps=0))
