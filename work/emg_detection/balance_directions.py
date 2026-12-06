"""Train-only operating-point calibration emphasizing the weakest of all states.

This adds a fixed class-logit bias, not model complexity. The base architecture
was selected by inner folds in notch_study.py. Calibration also sees only the
two outer training runs. Every tried operating point is saved.
"""

from dataclasses import asdict
import csv
import json
import numpy as np
from threadpoolctl import threadpool_limits

from detectors import metrics
from features import extract
from recordings import load_run
from notch_study import Config
from refine import HERE, ROOT, bank, fit, predict_parameters, decide

POST = [(bias, confidence, tau) for bias in [-.4, -.2, 0., .2, .4, .6]
        for confidence in [0., .5, .65] for tau in [0., .06, .12]]


def output(p, magnitude, post):
    bias, confidence, tau = post
    biased = p*np.exp([bias, 0., -bias])
    biased /= biased.sum(axis=1, keepdims=True)
    return decide(biased, magnitude, (confidence, tau))


def score(m):
    return min(m["extension_recall"], m["flexion_recall"], m["rest_recall"])-.25*m["wrong_direction_active"]


def main(method="direction_balanced_mlp", iterations=700, result_name="direction_balance.json"):
    out = HERE / "results"
    runs = [load_run(p) for p in sorted((ROOT / "runs").glob("*.bin"))]
    base = json.loads((out / "notch_study.json").read_text())
    results, searches, predictions = [], [], []
    all_y, all_pred, all_stable = [], [], []
    for held in range(3):
        config = Config(**next(f["config"] for f in base["folds"] if f["held_out"] == runs[held].name))
        frames = [extract(r, config.window, True, config.high_pass, config.low_pass, config.notch_q) for r in runs]
        xs = [bank(f)[0] for f in frames]
        train = [i for i in range(3) if i != held]
        inner = []
        for validation in train:
            training = [i for i in train if i != validation]
            trained = fit(config, [frames[i] for i in training], [xs[i] for i in training],
                          training_stable=False, direction_selection=True, neurons=config.neurons,
                          iterations=iterations)
            p, magnitude = predict_parameters(trained, xs[validation])
            inner.append([score(metrics(frames[validation].y, output(p, magnitude, post))) for post in POST])
        index = int(np.mean(inner, axis=0).argmax())
        post = POST[index]
        searches.append(dict(held_out=runs[held].name, config=asdict(config), post_grid=POST, scores=inner))
        trained = fit(config, [frames[i] for i in train], [xs[i] for i in train],
                      training_stable=False, direction_selection=True, neurons=config.neurons,
                      iterations=iterations)
        p, magnitude = predict_parameters(trained, xs[held])
        predicted = output(p, magnitude, post)
        f = frames[held]
        result = dict(method=method, held_out=f.run, config=asdict(config), optimizer_iterations=iterations,
            direction_bias=post[0], confidence=post[1], smoothing_s=post[2], training_converged=trained[-1],
            all=metrics(f.y, predicted), stable=metrics(f.y[f.stable], predicted[f.stable]))
        results.append(result)
        print(json.dumps(result), flush=True)
        all_y.append(f.y)
        all_pred.append(predicted)
        all_stable.append(f.stable)
        with (out / f"predictions_{method}_{f.run}.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["time_s", "manual", "predicted", "stable_direction"])
            writer.writerows(zip(f.t, f.y, predicted, f.stable))
    y, predicted, stable = np.concatenate(all_y), np.concatenate(all_pred), np.concatenate(all_stable)
    result = dict(method=method, all=metrics(y, predicted), stable=metrics(y[stable], predicted[stable]))
    (out / result_name).write_text(json.dumps(dict(folds=results, pooled=[result], search=searches), indent=2))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
