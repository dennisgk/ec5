"""Nested leave-one-entire-run-out evaluation; no random overlapping-window split."""

from collections import Counter
from dataclasses import asdict
from pathlib import Path
import csv
import json
import time
from threadpoolctl import threadpool_limits

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from detectors import CLASSES, FAMILIES, Detector, candidates, metrics
from detectors import Config, feature_matrix
from features import extract
from portable import probabilities as portable_probabilities
from recordings import load_run

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
POSTPROCESS = [(confidence, smooth) for confidence in [0., .5, .65] for smooth in [0., .1]]


def main():
    output = HERE / "results"
    output.mkdir(exist_ok=True)
    models = output / "models"
    models.mkdir(exist_ok=True)
    runs = [load_run(path) for path in sorted((ROOT / "runs").glob("*.bin"))]
    if len(runs) != 3 or not all(r.audit["synchronized"] for r in runs):
        raise ValueError("Expected three synchronized runs for the declared protocol")
    cache = {n: [extract(run, n) for run in runs] for n in [128, 256, 512]}
    results = []
    predictions = {}
    fitted = {}
    started = time.perf_counter()
    for family in FAMILIES:
        for held in range(3):
            train = [i for i in range(3) if i != held]
            ranked = []
            for config in candidates(family):
                inner = []
                for validation in train:
                    training = [i for i in train if i != validation]
                    detector = Detector(config).fit([cache[config.window][i] for i in training])
                    frame = cache[config.window][validation]
                    # Fit model once; the small output postprocessing grid is evaluated
                    # exclusively on these inner held-out training runs.
                    inner.append([metrics(frame.y, detector.predict(frame, *post)[0])["objective"]
                                  for post in POSTPROCESS])
                inner_score = np.mean(inner, axis=0)
                post_index = int(np.argmax(inner_score))
                ranked.append((float(inner_score[post_index]), config, POSTPROCESS[post_index]))
            score, config, post = max(ranked, key=lambda item: item[0])
            detector = Detector(config).fit([cache[config.window][i] for i in train])
            frame = cache[config.window][held]
            predicted, probability = detector.predict(frame, *post)
            result = dict(method=family, held_out=runs[held].name, config=asdict(config),
                          confidence=post[0], smoothing_s=post[1], inner_score=score,
                          training_converged=detector.converged,
                          all=metrics(frame.y, predicted),
                          stable=metrics(frame.y[frame.stable], predicted[frame.stable]))
            results.append(result)
            predictions[(family, held)] = (frame, predicted)
            fitted[(family, held)] = (detector, post)
            artifact = detector.export()
            artifact["confidence"], artifact["smoothing_s"] = post
            artifact["training_runs"] = [runs[i].name for i in train]
            artifact["held_out_run"] = runs[held].name
            x = feature_matrix(frame, family)
            p_reference = detector.probabilities(frame)
            p_portable = portable_probabilities(artifact, x)
            max_error = float(np.max(np.abs(p_reference-p_portable)))
            if max_error > 1e-6:
                raise AssertionError(f"Portable inference mismatch: {family} {max_error}")
            p32 = portable_probabilities(artifact, x, float32=True)
            result["portable_float32_max_probability_error"] = float(np.max(np.abs(p_reference-p32)))
            result["portable_float32_class_disagreements"] = int(np.sum(p_reference.argmax(axis=1) != p32.argmax(axis=1)))
            (models / f"{family}_held_{runs[held].name}.json").write_text(json.dumps(artifact, indent=2))
            print(json.dumps({"method": family, "held": runs[held].name, "config": asdict(config),
                              "balanced": result["all"]["balanced_accuracy"],
                              "active": result["all"]["active_direction_recall"],
                              "opposite": result["all"]["wrong_direction_active"]}), flush=True)
    pooled = []
    for family in FAMILIES:
        y = np.concatenate([predictions[(family, i)][0].y for i in range(3)])
        pred = np.concatenate([predictions[(family, i)][1] for i in range(3)])
        stable = np.concatenate([predictions[(family, i)][0].stable for i in range(3)])
        pooled.append(dict(method=family, all=metrics(y, pred), stable=metrics(y[stable], pred[stable])))
    baseline_y = np.concatenate([cache[256][i].y for i in range(3)])
    payload = dict(protocol="nested leave-one-run-out; three outer folds; two inner folds",
                   seconds=time.perf_counter()-started, folds=results, pooled=pooled,
                   always_neutral=metrics(baseline_y, np.zeros_like(baseline_y)))
    (output / "evaluation.json").write_text(json.dumps(payload, indent=2))
    for family in FAMILIES:
        selected = [r for r in results if r["method"] == family]
        keys = [(json.dumps(r["config"], sort_keys=True), r["confidence"], r["smoothing_s"]) for r in selected]
        config_json, confidence, smoothing = Counter(keys).most_common(1)[0][0]
        config = Config(**json.loads(config_json))
        final = Detector(config).fit(cache[config.window])
        artifact = final.export()
        artifact.update(confidence=confidence, smoothing_s=smoothing,
                        training_runs=[r.name for r in runs],
                        note="Full-data prototype; evaluate on a NEW recording. Reported CV metrics use separate fold models.")
        (models / f"{family}_full_data.json").write_text(json.dumps(artifact, indent=2))
    for family in FAMILIES:
        with (output / f"predictions_{family}.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["held_out_run", "time_s", "manual", "predicted", "stable_label"])
            for i in range(3):
                frame, pred = predictions[(family, i)]
                writer.writerows(zip([frame.run]*len(pred), frame.t, frame.y, pred, frame.stable))
        fig, axes = plt.subplots(3, 1, figsize=(15, 8), sharey=True)
        for i, ax in enumerate(axes):
            frame, pred = predictions[(family, i)]
            ax.step(frame.t, frame.y, where="post", color="black", lw=1.4, label="Manual")
            ax.plot(frame.t, pred, color="#1386c8", lw=.9, alpha=.9, label="Held-out prediction")
            ax.set_title(frame.run)
            ax.set_ylim(-1.15, 1.15)
            ax.set_ylabel("Normalized command")
            ax.grid(alpha=.2)
            ax.legend(loc="upper right")
        axes[-1].set_xlabel("Device time (s)")
        fig.tight_layout()
        fig.savefig(output / f"predictions_{family}.png", dpi=160)
        plt.close(fig)
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    labels = [p["method"].replace("_", "\n") for p in pooled]
    for ax, metric, title in zip(axes,
        ["active_direction_recall", "rest_recall", "wrong_direction_active"],
        ["Active direction correct (higher is better)", "Correctly stopped at rest (higher is better)",
         "Opposite direction during activity (lower is better)"]):
        values = [100*p["all"][metric] for p in pooled]
        bars = ax.bar(labels, values, color="#2786ad")
        ax.bar_label(bars, fmt="%.1f%%", padding=3)
        ax.set_ylim(0, 105)
        ax.set_title(title, fontsize=10)
    fig.tight_layout()
    fig.savefig(output / "comparison.png", dpi=160)
    print(json.dumps(pooled, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
