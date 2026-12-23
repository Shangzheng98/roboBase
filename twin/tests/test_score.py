"""Run from the repository root with python3 -m unittest discover -s twin/tests."""
from math import inf, nan, radians
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from score import score


def track(identity=0, x=0, y=0, angle=0, observed=True):
    return [identity, x, y, radians(angle), observed]


def frame(*tracks, truth=None):
    return {"truth": [[0, 0, 0, 1]] if truth is None else truth,
            "modern": list(tracks), "classic": []}


class ScoreTest(unittest.TestCase):
    def test_empty_and_missing_are_not_perfect(self):
        result = score([], "modern")
        self.assertIsNone(result["cm"])
        self.assertIsNone(result["deg"])
        self.assertEqual(result["coverage"], 0)
        self.assertEqual(result["series"], [])
        result = score([frame(track()), frame(track(), truth=[])], "classic")
        self.assertEqual(result["series"], [[None, None, 0, [None]], [None, None, 0, []]])
        self.assertIsNone(result["cm"])

    def test_missing_interpolation_and_reappearance(self):
        frames = [frame(track(x=3, y=4)), frame(),
                  frame(track(observed=False), truth=[[0, 0, 0, 0]]),
                  frame(), frame(track(3, x=10))]
        result = score(frames, "modern")
        self.assertEqual(result["seen"], 2 / 5)
        self.assertEqual(result["coverage"], 3 / 5)
        self.assertEqual(result["cm"], 5)
        self.assertEqual(result["switches"], 1)
        self.assertEqual(result["series"][-1], [10, 0, 1, [3]])
        self.assertEqual(result["series"][2][-1], [0])

    def test_quarter_turn_symmetry_and_wrap(self):
        cases = [(0, 90, 0), (0, 45, 45), (46, -46, 2), (359, 1, 2), (5, -263, 2)]
        for actual, measured, error in cases:
            row = frame(track(angle=measured), truth=[[0, 0, radians(actual), 0]])
            self.assertAlmostEqual(score([row], "modern")["deg"], error)

    def test_assignment_is_global_bijective_and_prefers_continuity_on_ties(self):
        # The nearest track to A is the only track B could possibly use.
        truth = [[0, 0, 0, 1], [35, 0, 0, 1]]
        a = frame(track("X", 10), track("Y", -20), truth=truth)
        b = frame(track("X", 18), track("Y", 18), truth=truth)
        c = frame(track("Y", 34), track("X", 0), truth=truth)
        d = frame(track("X", 1), truth=truth)
        result = score([a, b, c, d], "modern")
        self.assertEqual([r[-1] for r in result["series"]],
                         [["Y", "X"], ["Y", "X"], ["X", "Y"], ["X", None]])
        self.assertEqual(result["coverage"], 7 / 8)
        self.assertEqual(result["switches"], 2)
        self.assertEqual(result["cm"], (20 + 25 + 18 + 17 + 1 + 0 + 1) / 7)

    def test_gate_and_invalid_estimates_count_as_extras(self):
        frames = [frame(track(0, x=30), track(1, x=30.1)),
                  frame(track(0, x=30.1), track(1, x=inf), track(2, angle=nan)),
                  frame(track(1), truth=[])]
        result = score(frames, "modern")
        self.assertEqual(result["cm"], 30)
        self.assertEqual(result["coverage"], 0.5)
        self.assertEqual(result["extra"], 5)

    def test_recovery_requires_three_good_direct_frames_after_reversal(self):
        good = frame(track(x=5, angle=95))
        rows = [good, good, good, good, frame(track(observed=False)), good,
                frame(track(x=5.1)), good, frame(track(angle=-5.1)), good, good, good]
        self.assertIsNone(score(rows, "modern")["recovery"])
        self.assertIsNone(score(rows[:-1], "modern", 2)["recovery"])
        self.assertEqual(score(rows, "modern", 2, 25)["recovery"], 360)
        self.assertEqual(score(rows, "modern", 0)["recovery"], 83)

    def test_invalid_inputs(self):
        with self.assertRaises(ValueError):
            score([frame(track(), track())], "modern")
        with self.assertRaises(ValueError):
            score([], "modern", fps=0)
        with self.assertRaises(ValueError):
            score([], "modern", reversal=-2)
