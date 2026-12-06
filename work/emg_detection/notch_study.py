"""Test mains rejection width and compact-network capacity without added DSP cost.

60 Hz Q=6/15/30 gives approximately 10/4/2 Hz notch bandwidth; harmonics use
Q=30. Each filter has the same biquad count. Capacity (8/16 neurons) is selected
inside the training folds, not by choosing the best held-out score afterward.
"""

from dataclasses import asdict, dataclass
import csv
import json
import numpy as np
from threadpoolctl import threadpool_limits

from detectors import metrics
from features import extract
from recordings import load_run
from refine import HERE, ROOT, bank, fit, predict_parameters, decide

POST = [(p, tau) for p in [0., .5, .65] for tau in [0., .06, .12]]
FILTERS = [(20, 450, 6.), (20, 450, 15.), (20, 450, 30.), (40, 250, 6.), (40, 250, 30.)]


@dataclass(frozen=True)
class Config:
    family: str
    window: int
    high_pass: int
    low_pass: int
    notch_q: float
    neurons: int
    strength: float = 10.


def main():
    out = HERE / "results"
    runs = [load_run(p) for p in sorted((ROOT / "runs").glob("*.bin"))]
    cache = {}
    for n in [64, 128]:
        for hp, lp, q in FILTERS:
            frames = [extract(run, n, True, hp, lp, q) for run in runs]
            cache[(n, hp, lp, q)] = frames, [bank(f)[0] for f in frames]
    results, searches = [], []
    ys, predictions, masks = [], [], []
    for held in range(3):
        train = [i for i in range(3) if i != held]
        ranked = []
        for key, (frames, xs) in cache.items():
            for neurons in [8, 16]:
                config = Config("notch_tuned_mlp", *key, neurons)
                inner = []
                for validation in train:
                    training = [i for i in train if i != validation]
                    trained = fit(config, [frames[i] for i in training], [xs[i] for i in training],
                                  training_stable=False, direction_selection=True, neurons=neurons)
                    p, magnitude = predict_parameters(trained, xs[validation])
                    inner.append([metrics(frames[validation].y, decide(p, magnitude, post))["objective"] for post in POST])
                scores = np.mean(inner, axis=0)
                index = int(scores.argmax())
                searches.append(dict(held_out=runs[held].name, config=asdict(config),
                                     post_grid=POST, inner_objectives=inner))
                ranked.append((scores[index], config, POST[index]))
                (out / "notch_search.json").write_text(json.dumps(searches, indent=2))
        _, config, post = max(ranked, key=lambda item: item[0])
        frames, xs = cache[(config.window, config.high_pass, config.low_pass, config.notch_q)]
        trained = fit(config, [frames[i] for i in train], [xs[i] for i in train],
                      training_stable=False, direction_selection=True, neurons=config.neurons)
        p, magnitude = predict_parameters(trained, xs[held])
        predicted = decide(p, magnitude, post)
        frame = frames[held]
        result = dict(method=config.family, held_out=frame.run, config=asdict(config),
            confidence=post[0], smoothing_s=post[1], training_converged=trained[-1],
            all=metrics(frame.y, predicted), stable=metrics(frame.y[frame.stable], predicted[frame.stable]),
            selected_features=np.array(bank(frame)[1])[trained[0].get_support()].tolist())
        results.append(result)
        print(json.dumps(result), flush=True)
        ys.append(frame.y)
        predictions.append(predicted)
        masks.append(frame.stable)
        with (out / f"predictions_notch_tuned_mlp_{frame.run}.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["time_s", "manual", "predicted", "stable_direction"])
            writer.writerows(zip(frame.t, frame.y, predicted, frame.stable))
    y, pred, stable = np.concatenate(ys), np.concatenate(predictions), np.concatenate(masks)
    pooled = [dict(method="notch_tuned_mlp", all=metrics(y, pred), stable=metrics(y[stable], pred[stable]))]
    (out / "notch_study.json").write_text(json.dumps(dict(folds=results, pooled=pooled), indent=2))
    print(json.dumps(pooled, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
