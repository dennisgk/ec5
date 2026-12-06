"""Checks for leakage, file integrity, neutral handling, and artifact separation."""

from pathlib import Path
import json
import tempfile
import unittest

import numpy as np

from detectors import feature_matrix, metrics
from features import extract, filtered
from recordings import Run, load_run
from refine import decide

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


class PipelineTests(unittest.TestCase):
    def test_crc_rejects_corrupted_real_recording(self):
        path = sorted((ROOT / "runs").glob("*.bin"))[0]
        data = bytearray(path.read_bytes())
        data[-1] ^= 1
        with tempfile.TemporaryDirectory(dir=HERE) as directory:
            bad = Path(directory) / "corrupt.bin"
            bad.write_bytes(data)
            with self.assertRaisesRegex(ValueError, "CRC mismatch"):
                load_run(bad)

    def test_future_samples_cannot_change_earlier_features(self):
        time = np.arange(5000)/1000
        values = [np.sin(2*np.pi*81*time), np.sin(2*np.pi*130*time)]
        run = Run("synthetic", {}, [time, time], values,
                  [np.arange(5000, dtype=np.uint32)]*2,
                  np.array([0., 2., 4.]), np.array([0., 1., -1.]), {})
        before = extract(run, 128)
        changed = [x.copy() for x in values]
        for x in changed:
            x[time >= 2.5] += 100000*np.cos(2*np.pi*27*time[time >= 2.5])
        altered = Run("synthetic", {}, run.times, changed, run.sequences, run.manual_t, run.manual_y, {})
        after = extract(altered, 128)
        mask = before.t < 2.5
        np.testing.assert_array_equal(before.t, after.t)
        np.testing.assert_allclose(before.td[mask], after.td[mask], atol=1e-12)
        np.testing.assert_allclose(before.spectral[mask], after.spectral[mask], atol=1e-12)
        np.testing.assert_allclose(feature_matrix(before, "temporal_lda")[mask],
                                   feature_matrix(after, "temporal_lda")[mask], atol=1e-12)
        from refine import bank
        np.testing.assert_allclose(bank(before)[0][mask], bank(after)[0][mask], atol=1e-12)

    def test_always_neutral_cannot_claim_high_balanced_accuracy(self):
        score = metrics(np.array([-1., 0., 1.]), np.zeros(3))
        self.assertAlmostEqual(score["balanced_accuracy"], 1/3)
        self.assertEqual(score["active_direction_recall"], 0)
        self.assertEqual(score["rest_recall"], 1)

    def test_explicit_neutral_and_uncertain_motion_gate(self):
        probability = np.array([[.05, .9, .05], [.9, .05, .05], [.2, .3, .5]])
        result = decide(probability, np.array([.5, .75, .25]), (.65, 0.))
        np.testing.assert_array_equal(result, [0., -.75, 0.])

    def test_every_exported_fold_excludes_held_out_run(self):
        artifacts = list((HERE / "results/models").glob("*_held_*.json"))
        self.assertGreaterEqual(len(artifacts), 15)
        for path in artifacts:
            artifact = json.loads(path.read_text())
            self.assertNotIn(artifact["held_out_run"], artifact["training_runs"])
            self.assertEqual(len(artifact["training_runs"]), 2)

    def test_selected_models_match_array_only_and_float32_inference(self):
        checks = json.loads((HERE / "results/selected_model_checks.json").read_text())
        self.assertEqual(len(checks), 9)
        for check in checks:
            self.assertLess(check["portable_float64_max_error"], 1e-6)
            self.assertLess(check["portable_float32_max_error"], 1e-5)
            self.assertEqual(check["float32_class_disagreements"], 0)


if __name__ == "__main__":
    unittest.main(verbosity=2)
