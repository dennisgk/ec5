"""Separate stopped/moving detection from active flexion/extension decoding.

The neutral gate is either linear or 16 depth-2 boosted trees; the active-only
direction network has eight tanh neurons. Shared DSP/features are evaluated
once. No calibration or test-label fitting is performed.
"""

from dataclasses import asdict, dataclass
import csv
import json
import warnings

import numpy as np
from sklearn.ensemble import GradientBoostingClassifier
from sklearn.linear_model import LogisticRegression, Ridge
from sklearn.neural_network import MLPClassifier
from sklearn.preprocessing import StandardScaler
from sklearn.utils.class_weight import compute_sample_weight
from threadpoolctl import threadpool_limits

from detectors import metrics
from features import extract, HOP_SECONDS
from recordings import load_run
from refine import HERE, ROOT, FILTERS, bank, DirectionFirstSelection

POST = [(gate, margin, tau) for gate in [.35, .5, .65] for margin in [0., .1] for tau in [0., .06, .12]]


@dataclass(frozen=True)
class Config:
    family: str
    window: int
    filtering: str
    strength: float


def fit(config, frames, xs):
    x = np.vstack(xs)
    y = np.concatenate([f.y for f in frames])
    labels = np.sign(y).astype(int)
    selector = DirectionFirstSelection().fit(x, labels)
    scaler = StandardScaler().fit(selector.transform(x))
    z = scaler.transform(selector.transform(x))
    active = labels != 0
    if config.family == "hierarchical_linear_gate":
        gate = LogisticRegression(C=1., class_weight="balanced", max_iter=1000)
        gate.fit(z, active)
    else:
        gate = GradientBoostingClassifier(n_estimators=16, max_depth=2, min_samples_leaf=50,
                                          learning_rate=.15, random_state=490)
        gate.fit(z, active, sample_weight=compute_sample_weight("balanced", active))
    direction = MLPClassifier(hidden_layer_sizes=(8,), activation="tanh", solver="lbfgs",
                              alpha=config.strength, max_iter=700, tol=1e-4, random_state=490)
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        direction.fit(z[active], labels[active], sample_weight=compute_sample_weight("balanced", labels[active]))
    magnitude = Ridge(alpha=50).fit(z[active], np.abs(y[active]),
        sample_weight=compute_sample_weight("balanced", np.rint(np.abs(y[active])*4).astype(int)))
    return selector, scaler, gate, direction, magnitude, not bool(caught)


def parameters(trained, x):
    selector, scaler, gate, direction, magnitude, _ = trained
    z = scaler.transform(selector.transform(x))
    return np.column_stack([gate.predict_proba(z)[:, 1], direction.predict_proba(z)[:, 1]]), np.clip(magnitude.predict(z), .05, 1.)


def decide(p, magnitude, post):
    gate, margin, tau = post
    p = p.copy()
    if tau:
        alpha = 1-np.exp(-HOP_SECONDS/tau)
        previous = np.array([0., .5])
        for i in range(len(p)):
            previous += alpha*(p[i]-previous)
            p[i] = previous
    labels = np.where(p[:, 1] >= .5, 1, -1)
    labels[(p[:, 0] < gate) | (np.abs(p[:, 1]-.5) < margin)] = 0
    return labels*magnitude


def main():
    out = HERE / "results"
    runs = [load_run(path) for path in sorted((ROOT / "runs").glob("*.bin"))]
    cache = {}
    for n in [64, 128]:
        for filtering in ["20_450_notches", "40_250_notches"]:
            hp, lp, notch = FILTERS[filtering]
            frames = [extract(run, n, notch, hp, lp) for run in runs]
            cache[(n, filtering)] = frames, [bank(f)[0] for f in frames]
    results, pooled = [], []
    for family in ["hierarchical_linear_gate", "hierarchical_tree_gate"]:
        outputs = []
        labels = []
        stable = []
        for held in range(3):
            train = [i for i in range(3) if i != held]
            ranked = []
            for n, filtering in cache:
                frames, xs = cache[(n, filtering)]
                for strength in [1., 10.]:
                    config = Config(family, n, filtering, strength)
                    inner = []
                    for validation in train:
                        training = [i for i in train if i != validation]
                        model = fit(config, [frames[i] for i in training], [xs[i] for i in training])
                        p, mag = parameters(model, xs[validation])
                        inner.append([metrics(frames[validation].y, decide(p, mag, post))["objective"] for post in POST])
                    scores = np.mean(inner, axis=0)
                    index = int(scores.argmax())
                    ranked.append((scores[index], config, POST[index]))
            _, config, post = max(ranked, key=lambda item: item[0])
            frames, xs = cache[(config.window, config.filtering)]
            model = fit(config, [frames[i] for i in train], [xs[i] for i in train])
            p, mag = parameters(model, xs[held])
            pred = decide(p, mag, post)
            f = frames[held]
            result = dict(method=family, held_out=f.run, config=asdict(config),
                gate_threshold=post[0], direction_margin=post[1], confidence=post[0], smoothing_s=post[2],
                training_converged=model[-1], all=metrics(f.y, pred), stable=metrics(f.y[f.stable], pred[f.stable]))
            results.append(result)
            print(json.dumps(result), flush=True)
            outputs.append(pred)
            labels.append(f.y)
            stable.append(f.stable)
            with (out / f"predictions_{family}_{f.run}.csv").open("w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(["time_s", "manual", "predicted", "stable_direction"])
                writer.writerows(zip(f.t, f.y, pred, f.stable))
        y, pred, mask = np.concatenate(labels), np.concatenate(outputs), np.concatenate(stable)
        pooled.append(dict(method=family, all=metrics(y, pred), stable=metrics(y[mask], pred[mask])))
        (out / "hierarchical.json").write_text(json.dumps(dict(folds=results, pooled=pooled), indent=2))
    print(json.dumps(pooled, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
