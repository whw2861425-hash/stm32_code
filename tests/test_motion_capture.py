"""Check 32/36-column capture compatibility and fixed metre distance units."""
import csv
import unittest
from pathlib import Path
from uuid import uuid4

import numpy as np

from analyze_vofa_parameters import MPS_PER_RPM, read_capture


class CaptureTests(unittest.TestCase):
    def capture(self, channels, rows, units="rpm", header=None):
        directory = Path(__file__).resolve().parent
        path = directory / f".test_capture_{uuid4().hex}.csv"
        try:
            with path.open("w", newline="", encoding="utf-8") as stream:
                writer = csv.writer(stream)
                writer.writerow(header or [f"I{i}" for i in range(channels)])
                writer.writerows(rows)
            return read_capture(path, units)
        finally:
            # Only remove the uniquely named fixture inside this test folder.
            assert path.resolve().parent == directory
            path.unlink(missing_ok=True)

    def test_legacy_and_motion_units(self):
        original = np.zeros((3, 36))
        original[:, 0] = [.02, .04, .06]
        original[:, [1, 7, 13, 19]] = .5
        original[:, [5, 11, 17, 23]] = 1680
        original[:, 32:] = [[1, -2, 3, -4], [1.01, -2.02, 3.03, -4.04],
                            [1.02, -2.04, 3.06, -4.08]]
        meta, native, _ = self.capture(36, original, "native")
        self.assertEqual(meta["source_channels"], 36)
        self.assertEqual(meta["encoder_distance_units"], "m")
        np.testing.assert_array_equal(native[:, 32:], original[:, 32:])
        np.testing.assert_allclose(native[:, 1], .5 / MPS_PER_RPM)
        np.testing.assert_allclose(native[:, 5], 100)
        _, rpm, _ = self.capture(36, original)
        np.testing.assert_array_equal(rpm, original)
        legacy_meta, legacy, _ = self.capture(32, original[:, :32], "native")
        self.assertIsNone(legacy_meta["encoder_distance_units"])
        np.testing.assert_array_equal(legacy, native[:, :32])

    def test_invalid_layout_is_rejected(self):
        with self.assertRaises(ValueError):
            self.capture(35, np.zeros((2, 35)))
        swapped = [f"I{i}" for i in range(36)]
        swapped[32], swapped[33] = swapped[33], swapped[32]
        with self.assertRaises(ValueError):
            self.capture(36, np.zeros((2, 36)), header=swapped)

    def test_invalid_distance_keeps_source_gap(self):
        rows = np.zeros((4, 36)); rows[:, 0] = [.02, .04, .06, .08]
        rows[1, 33] = float("nan")
        meta, data, indices = self.capture(36, rows)
        self.assertEqual(meta["excluded_rows"][0]["csv_line"], 3)
        self.assertEqual(meta["breaks"][0]["csv_line"], 4)
        np.testing.assert_array_equal(indices, [0, 2, 3])
        self.assertEqual(len(data), 3)

    def test_boot_reset_cannot_be_joined(self):
        rows = np.zeros((4, 36)); rows[:, 0] = [1, 1.02, .02, .04]
        rows[:, 32:] = [[5]*4, [5.01]*4, [0]*4, [.01]*4]
        meta, _, _ = self.capture(36, rows)
        self.assertEqual(meta["breaks"][0]["csv_line"], 4)
        self.assertLess(meta["breaks"][0]["dt_s"], 0)

    def test_pose_units_and_validity(self):
        rows=np.zeros((3,41)); rows[:,0]=[.02,.04,.06]
        rows[:,36:]=[[1,-2,.3,.01,1],[1.01,-2.01,.31,.03,1],[1.02,-2.02,.32,.05,2]]
        meta,data,indices=self.capture(41,rows,"native")
        self.assertEqual(meta["source_channels"],41)
        self.assertEqual(meta["pose_units"]["yaw"],"rad")
        np.testing.assert_array_equal(data[:,36:],rows[:2,36:])
        self.assertEqual(meta["excluded_rows"][0]["csv_line"],4)
        np.testing.assert_array_equal(indices,[0,1])


if __name__ == "__main__":
    unittest.main()
