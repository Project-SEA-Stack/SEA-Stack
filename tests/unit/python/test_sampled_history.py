"""Regression coverage contracts for uniformly sampled simulation output."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "regression" / "utilities"))
from sampled_history import channel_errors, every_nth_sample, validate_grid, validate_same_times


class SampledHistoryTest(unittest.TestCase):
    def test_imported_wave_heave_requires_motion(self):
        root = Path(__file__).resolve().parents[3]
        reference = root / "data/reference_data/sphere/ss_ref_sphere_irreg_waves_eta.txt"
        script = root / "tests/regression/sphere/compare_sphere_irreg_waves_eta.py"
        with reference.open() as stream:
            header = stream.readline() + stream.readline()
            samples = np.loadtxt(stream)
        env = dict(os.environ, SEASTACK_LONG_TESTS="0", MPLBACKEND="Agg")
        with tempfile.TemporaryDirectory() as tmp:
            result = Path(tmp) / "heave.txt"
            status_file = result.parent / "sphere_irreg_waves_eta.status.json"
            for motionless in (False, True):
                with self.subTest(motionless=motionless):
                    if motionless:
                        samples[:, 1] = samples[:, 1].mean()
                        np.savetxt(result, samples, header=header.rstrip(), comments="", fmt="%.6f")
                    else:
                        shutil.copyfile(reference, result)
                    process = subprocess.run([sys.executable, str(script), str(reference), str(result)],
                                             env=env, capture_output=True, text=True)
                    self.assertEqual(process.returncode, int(motionless), process.stdout + process.stderr)
                    status = json.loads(status_file.read_text())
                    self.assertEqual(status["status"], "FAIL" if motionless else "PASS")
                    metrics = status["metrics"]
                    self.assertEqual(metrics["compared_samples"], 40001)
                    self.assertAlmostEqual(metrics["rms_limit"], 1e-4 * np.sqrt(40001))
                    self.assertEqual(metrics["max_limit"], 0.02)
                    if motionless:
                        self.assertGreater(metrics["rms"], metrics["rms_limit"])
                        self.assertGreater(metrics["max_abs"], metrics["max_limit"])
                    else:
                        self.assertEqual(metrics["max_abs"], 0.0)

    def test_constant_error_has_same_physical_units_at_both_resolutions(self):
        for samples in (100, 10000):
            expected = np.zeros((samples, 2))
            rms, maximum = channel_errors(expected, expected + [1.0, -0.5])
            np.testing.assert_equal(rms, [1.0, 0.5])
            np.testing.assert_equal(maximum, [1.0, 0.5])

    def test_requested_grid(self):
        times = 0.02 * np.arange(1, 101)
        history = np.column_stack((times, np.sin(times)))
        contract = dict(samples=100, columns=2, first_time=0.02, interval=0.02)
        validate_grid(history, **contract)
        # The same prefix is legitimate only under its own short-window contract.
        validate_grid(history[:20], **dict(contract, samples=20))
        for invalid in (history[:20], np.delete(history, 30, axis=0), history[:, :1],
                        history[::-1], history + [4.0, 0.0]):
            with self.subTest(shape=invalid.shape), self.assertRaises(ValueError):
                validate_grid(invalid, **contract)
        for column, value in ((0, times[19]), (1, np.nan), (1, np.inf)):
            invalid = history.copy()
            invalid[20, column] = value
            with self.assertRaises(ValueError):
                validate_grid(invalid, **contract)

    def test_reference_with_every_nth_sample(self):
        # A run of 1001 samples and a reference that holds every 10th of them.
        run_times = 0.01 * np.arange(1001)
        run_values = np.sin(run_times)
        reference_times = run_times[::10].copy()
        times, values = every_nth_sample(run_times, run_values, 10)
        validate_same_times(reference_times, times)
        np.testing.assert_array_equal(values, run_values[::10])  # the run's own samples, not interpolated
        # Stride 1 leaves the run as it is.
        times, values = every_nth_sample(run_times, run_values, 1)
        np.testing.assert_array_equal(times, run_times)
        np.testing.assert_array_equal(values, run_values)
        # A trailing part of the run shorter than one stride is not in the reference.
        times, _ = every_nth_sample(run_times[:997], run_values[:997], 10)
        validate_same_times(reference_times[:100], times)
        # A different stride, a different time step or a shifted run is not the reference's grid.
        for wrong_times, stride in ((run_times, 5), (run_times, 20), (0.5 * run_times, 10), (run_times[1:], 10)):
            with self.subTest(stride=stride, first=wrong_times[0], step=wrong_times[1] - wrong_times[0]):
                times, _ = every_nth_sample(wrong_times, np.zeros_like(wrong_times), stride)
                with self.assertRaises(ValueError):
                    validate_same_times(reference_times, times)
        for invalid in (0, -2, 2.5):
            with self.assertRaises(ValueError):
                every_nth_sample(run_times, run_values, invalid)


if __name__ == "__main__":
    unittest.main()
