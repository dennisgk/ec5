"""Test learning direction transitions as well as settled activity.

All training frames are used, including neutral/onset/release transitions.
Feature selection stays within each training fold. The held-out timeline is
never shortened to improve the primary result. Models still have <=12 neurons
or <=48 boosting rounds of depth-2 trees.
"""

from dataclasses import asdict
import csv
import json
import numpy as np
from threadpoolctl import threadpool_limits

from detectors import metrics
from features import extract
from recordings import load_run
from refine import HERE, ROOT, FILTERS, Config, bank, fit, predict_parameters, decide

POST = [(p, tau) for p in [0., .5, .65] for tau in [0., .06, .12]]


def configs(family):
    strengths = [.1, .5] if family.endswith("lda") else [10.] if family.endswith("12") else [1., 10.] if "mlp" in family else [24., 48.]
    return [Config(family, window, filtering, strength) for window in [64, 128]
            for filtering in ["20_450_notches", "40_250_notches", "80_450_notches"]
            for strength in strengths]


def main():
    out = HERE / "results"
    runs = [load_run(p) for p in sorted((ROOT / "runs").glob("*.bin"))]
    cache = {}
    for window in [64, 128]:
        for filtering in ["20_450_notches", "40_250_notches", "80_450_notches"]:
            hp, lp, notch = FILTERS[filtering]
            frames = [extract(run, window, notch, hp, lp) for run in runs]
            cache[(window, filtering)] = frames, [bank(f)[0] for f in frames]
    results, pooled = [], []
    for family in ["continuous_lda", "continuous_mlp8", "continuous_mlp12", "continuous_boosted"]:
        ys, predictions, masks = [], [], []
        for held in range(3):
            train = [i for i in range(3) if i != held]
            ranked = []
            for config in configs(family):
                frames, xs = cache[(config.window, config.filtering)]
                inner = []
                for validation in train:
                    training = [i for i in train if i != validation]
                    trained = fit(config, [frames[i] for i in training], [xs[i] for i in training],
                                  training_stable=False, direction_selection=True)
                    p, magnitude = predict_parameters(trained, xs[validation])
                    inner.append([metrics(frames[validation].y, decide(p, magnitude, post))["objective"] for post in POST])
                scores = np.mean(inner, axis=0)
                index = int(scores.argmax())
                ranked.append((scores[index], config, POST[index]))
            score, config, post = max(ranked, key=lambda item: item[0])
            frames, xs = cache[(config.window, config.filtering)]
            trained = fit(config, [frames[i] for i in train], [xs[i] for i in train],
                          training_stable=False, direction_selection=True)
            p, magnitude = predict_parameters(trained, xs[held])
            predicted = decide(p, magnitude, post)
            frame = frames[held]
            result = dict(method=family, held_out=frame.run, config=asdict(config),
                confidence=post[0], smoothing_s=post[1], training_converged=trained[-1],
                all=metrics(frame.y, predicted), stable=metrics(frame.y[frame.stable], predicted[frame.stable]),
                selected_features=np.array(bank(frame)[1])[trained[0].get_support()].tolist())
            results.append(result)
            print(json.dumps(result), flush=True)
            ys.append(frame.y)
            predictions.append(predicted)
            masks.append(frame.stable)
            with (out / f"predictions_{family}_{frame.run}.csv").open("w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(["time_s", "manual", "predicted", "stable_direction"])
                writer.writerows(zip(frame.t, frame.y, predicted, frame.stable))
        y, pred, stable = np.concatenate(ys), np.concatenate(predictions), np.concatenate(masks)
        pooled.append(dict(method=family, all=metrics(y, pred), stable=metrics(y[stable], pred[stable])))
        (out / "continuous.json").write_text(json.dumps(dict(folds=results, pooled=pooled), indent=2))
    print(json.dumps(pooled, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
