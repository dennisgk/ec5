"""Evaluate a FROZEN exported model on a recording; never fit or tune anything."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from detectors import metrics
from features import extract
from portable import probabilities
from recordings import load_run
from refine import bank, decide


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--run", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    artifact = json.loads(args.model.read_text())
    run = load_run(args.run)
    digest = hashlib.sha256(args.run.read_bytes()).hexdigest()
    if run.name in artifact["training_runs"] or digest in artifact.get("training_sha256", []):
        raise ValueError("This recording was used to train the model; it is not a new test")
    config = artifact["config"]
    if "high_pass" in config:
        hp, lp, q = config["high_pass"], config["low_pass"], config["notch_q"]
        notch = True
    else:
        from refine import FILTERS
        hp, lp, notch = FILTERS[config["filtering"]]
        q = 30.
    frame = extract(run, config["window"], notch, hp, lp, q)
    x, names = bank(frame)
    indices = artifact["feature_indices"]
    if np.array(names)[indices].tolist() != artifact["feature_names"]:
        raise ValueError("The feature schema no longer matches this model")
    p = probabilities(artifact, x)
    z = (x[:, indices]-artifact["feature_mean"])/artifact["feature_scale"]
    magnitude = np.clip(z @ artifact["magnitude"]["weights"] + artifact["magnitude"]["bias"], .05, 1.)
    predicted = decide(p, magnitude, (artifact["confidence"], artifact["smoothing_s"]))
    result = dict(run=run.name, model=args.model.name, retrained=False,
                  all=metrics(frame.y, predicted), stable=metrics(frame.y[frame.stable], predicted[frame.stable]))
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "evaluation.json").write_text(json.dumps(result, indent=2))
    with (args.output / "predictions.csv").open("w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["time_s", "manual", "predicted", "stable_direction"])
        writer.writerows(zip(frame.t, frame.y, predicted, frame.stable))
    fig, ax = plt.subplots(figsize=(15, 4))
    ax.step(frame.t, frame.y, where="post", color="black", label="Manual")
    ax.plot(frame.t, predicted, lw=.9, label="Frozen model")
    ax.set_xlabel("Device time (s)")
    ax.set_ylabel("Normalized command")
    ax.set_ylim(-1.1, 1.1)
    ax.legend()
    ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(args.output / "predictions.png", dpi=160)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
