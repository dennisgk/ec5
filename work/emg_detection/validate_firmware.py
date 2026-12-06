"""Replay the original recordings through the actual C firmware detector.

Checks causal filters, all 78 features, model coefficients, posterior smoothing,
neutral decisions and signed magnitudes against the independent Python pipeline.
Does not retrain, tune thresholds, or operate hardware.
"""

from pathlib import Path
import json
import subprocess

import numpy as np

from features import extract
from portable import probabilities
from recordings import load_run
from refine import bank

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUTPUT = HERE / "results/firmware_validation"
INPUT_DTYPE = np.dtype([("time", "<u8"), ("sequence", "<u4"),
                        ("board", "<u4"), ("mv", "<f4")])
OUTPUT_DTYPE = np.dtype([("time", "<u8"), ("features", "<f4", 78),
                         ("probability", "<f4", 3), ("command", "<f4")])


def main():
    OUTPUT.mkdir(exist_ok=True)
    report = []
    for path in sorted((ROOT / "runs").glob("*.bin")):
        run = load_run(path)
        channels = []
        for board in range(2):
            records = np.empty(len(run.times[board]), dtype=INPUT_DTYPE)
            # A common nonzero epoch keeps the C sentinel independent of run start.
            records["time"] = np.rint(run.times[board] * 1e6).astype(np.uint64) + 1000000
            records["sequence"] = run.sequences[board]
            records["board"] = board
            records["mv"] = run.values[board]
            channels.append(records)
        records = np.concatenate(channels)
        records = records[np.argsort(records["time"], kind="stable")]
        source = OUTPUT / f"{run.name}.input.bin"
        records.tofile(source)
        for kind in range(1, 4):
            model = json.loads((HERE / f"results/firmware_models/model_{kind}.json").read_text())
            n = model["config"]["window"]
            frame = extract(run, n, True, 20, 450, 15. if kind == 2 else 30.)
            features, _ = bank(frame)
            target = OUTPUT / f"{run.name}_{kind}.output.bin"
            subprocess.run([str(ROOT / "exoskeleton_controller/build/learned_detector_test.exe"),
                            str(kind), str(source), str(target)], check=True)
            actual = np.fromfile(target, OUTPUT_DTYPE)
            assert len(actual) == len(frame.t), (len(actual), len(frame.t))
            assert np.max(np.abs((actual["time"].astype(np.int64) - 1000000) / 1e6 - frame.t)) < 1e-6
            raw = probabilities(model, features)
            posterior = np.array([0., 1., 0.])
            smoothed = np.empty_like(raw)
            alpha = 1 - np.exp(-.02 / model["smoothing_s"])
            for i, probability in enumerate(raw):
                posterior += alpha * (probability - posterior)
                smoothed[i] = posterior
            selected = features[:, model["feature_indices"]]
            scaled = (selected - model["feature_mean"]) / model["feature_scale"]
            magnitude = np.clip(scaled @ model["magnitude"]["weights"] + model["magnitude"]["bias"], .05, 1.)
            direction = smoothed.argmax(axis=1) - 1
            expected = np.where(smoothed.max(axis=1) >= .5, direction * magnitude, 0.)
            feature_error = np.abs(actual["features"] - features)
            item = dict(run=run.name, kind=kind, frames=len(actual),
                        max_feature_error=float(feature_error.max()),
                        p99_feature_error=float(np.percentile(feature_error, 99)),
                        max_probability_error=float(np.abs(actual["probability"] - smoothed).max()),
                        direction_agreement=float(np.mean(np.sign(expected) == np.sign(actual["command"]))),
                        max_command_error=float(np.abs(expected - actual["command"]).max()))
            report.append(item)
            print(json.dumps(item), flush=True)
            np.savez_compressed(OUTPUT / f"{run.name}_{kind}.comparison.npz",
                                time=frame.t, expected=expected, actual=actual["command"],
                                feature_error=feature_error)
            assert item["direction_agreement"] > .999
            assert item["p99_feature_error"] < .001
            assert item["max_probability_error"] < .01
    (OUTPUT / "report.json").write_text(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
