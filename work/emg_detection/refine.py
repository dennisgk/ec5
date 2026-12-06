"""Bounded second-stage study: filter choices, spectral history and small models.

Same nested, whole-run holdouts as experiment.py. More development on these
recordings is exploratory, not a substitute for a newly collected final test.
No shifted labels, future samples, random-window splits, or repetition timers.
"""

from dataclasses import asdict, dataclass
from pathlib import Path
import csv
import json
import warnings

import numpy as np
from sklearn.discriminant_analysis import LinearDiscriminantAnalysis
from sklearn.ensemble import GradientBoostingClassifier
from sklearn.exceptions import ConvergenceWarning
from sklearn.feature_selection import SelectKBest, f_classif
from sklearn.linear_model import Ridge
from sklearn.neural_network import MLPClassifier
from sklearn.preprocessing import StandardScaler
from sklearn.utils.class_weight import compute_sample_weight
from threadpoolctl import threadpool_limits

from detectors import CLASSES, metrics
from features import BANDS, HOP_SECONDS, extract
from recordings import load_run

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
FILTERS = {
    "20_450_notches": (20, 450, True),
    "40_250_notches": (40, 250, True),
    "80_450_notches": (80, 450, True),
    "20_450_no_notch": (20, 450, False),
}
POST = [(p, tau) for p in [0., .5, .65] for tau in [0., .1, .2]]


def history(x, seconds):
    lag = round(seconds / HOP_SECONDS)
    return x-np.vstack([np.repeat(x[:1], lag, axis=0), x[:-lag]])


def bank(frame):
    # More detail than a single envelope: which frequency bands increased or
    # decreased recently? FFTs are 128/256 points, as already supported onboard.
    amplitude = np.log(frame.rms+1e-6)
    spectrum = frame.spectral[:, :10]
    x = [frame.td, frame.spectral]
    names = frame.td_names + frame.spectral_names
    for seconds in [.04, .10, .25, .50, 1.]:
        x.append(history(amplitude, seconds))
        names.extend(f"emg{b}_log_rms_change_{seconds}s" for b in range(2))
    for seconds in [.10, .25, .50]:
        x.append(history(spectrum, seconds))
        names.extend(f"emg{b}_log_band_{lo}_{hi}_change_{seconds}s"
                     for b in range(2) for lo, hi in BANDS)
    # Relative within-channel spectral composition does not depend on absolute gain.
    composition = spectrum.reshape(-1, 2, 5)
    composition = composition-np.logaddexp.reduce(composition, axis=2, keepdims=True)
    x.append(composition.reshape(-1, 10))
    names.extend(f"emg{b}_log_band_fraction_{lo}_{hi}" for b in range(2) for lo, hi in BANDS)
    return np.column_stack(x), names


@dataclass(frozen=True)
class Config:
    family: str
    window: int
    filtering: str
    strength: float


def configurations(family):
    strengths = [.1, .5] if family == "rich_lda" else [1., 10.] if family == "rich_mlp8" else [24., 48.]
    return [Config(family, n, filtering, strength) for n in [128, 256]
            for filtering in FILTERS for strength in strengths]


class DirectionFirstSelection:
    """Twelve activity features plus twelve direction features, training data only."""
    def fit(self, x, labels):
        active = labels != 0
        direction_score = np.nan_to_num(f_classif(x[active], labels[active])[0])
        activity_score = np.nan_to_num(f_classif(x, active.astype(int))[0])
        chosen = list(np.argsort(direction_score)[::-1][:12])
        for index in np.argsort(activity_score)[::-1]:
            if index not in chosen:
                chosen.append(index)
            if len(chosen) == 24:
                break
        self.support = np.zeros(x.shape[1], dtype=bool)
        self.support[chosen] = True
        return self

    def transform(self, x):
        return x[:, self.support]

    def get_support(self):
        return self.support


def fit(config, frames, xs, training_stable=True, direction_selection=False, neurons=None, iterations=700):
    masks = [f.stable if training_stable else np.ones(len(f.y), dtype=bool) for f in frames]
    x = np.vstack([x[mask] for x, mask in zip(xs, masks)])
    y = np.concatenate([f.y[mask] for f, mask in zip(frames, masks)])
    labels = np.sign(y).astype(int)
    selector = (DirectionFirstSelection() if direction_selection else SelectKBest(f_classif, k=24)).fit(x, labels)
    selected = selector.transform(x)
    scaler = StandardScaler().fit(selected)
    z = scaler.transform(selected)
    weights = compute_sample_weight("balanced", labels)
    if config.family.endswith("lda"):
        model = LinearDiscriminantAnalysis(solver="lsqr", shrinkage=config.strength, priors=np.ones(3)/3)
        model.fit(z, labels)
        converged = True
    elif "mlp" in config.family:
        neurons = neurons or (12 if config.family.endswith("12") else 8)
        model = MLPClassifier(hidden_layer_sizes=(neurons,), activation="tanh", solver="lbfgs",
                              alpha=config.strength, max_iter=iterations, tol=1e-4, random_state=490)
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always", ConvergenceWarning)
            model.fit(z, labels, sample_weight=weights)
        converged = not any(issubclass(w.category, ConvergenceWarning) for w in caught)
    else:
        model = GradientBoostingClassifier(n_estimators=int(config.strength), max_depth=2,
                    learning_rate=.08, min_samples_leaf=50, subsample=1., random_state=490)
        model.fit(z, labels, sample_weight=weights)
        converged = True
    magnitude = Ridge(alpha=50).fit(z, np.abs(y), sample_weight=compute_sample_weight("balanced", np.rint(np.abs(y)*4).astype(int)))
    return selector, scaler, model, magnitude, converged


def predict_parameters(trained, x):
    selector, scaler, model, magnitude, converged = trained
    z = scaler.transform(selector.transform(x))
    return model.predict_proba(z), np.clip(magnitude.predict(z), .05, 1.)


def decide(probability, magnitude, post):
    confidence, tau = post
    p = probability.copy()
    if tau:
        alpha = 1-np.exp(-HOP_SECONDS/tau)
        previous = np.array([0., 1., 0.])
        for index in range(len(p)):
            previous += alpha*(p[index]-previous)
            p[index] = previous
    best = p.argmax(axis=1)
    labels = CLASSES[best].copy()
    labels[p[np.arange(len(p)), best] < confidence] = 0
    return labels*magnitude


def main():
    out = HERE / "results"
    runs = [load_run(p) for p in sorted((ROOT / "runs").glob("*.bin"))]
    cache = {}
    for window in [128, 256]:
        for filtering, spec in FILTERS.items():
            frames = [extract(run, window, spec[2], spec[0], spec[1]) for run in runs]
            cache[(window, filtering)] = (frames, [bank(f)[0] for f in frames])
    results, pooled = [], []
    for family in ["rich_lda", "rich_mlp8", "small_boosted_trees"]:
        ys, predictions, masks = [], [], []
        for held in range(3):
            train = [i for i in range(3) if i != held]
            ranked = []
            for config in configurations(family):
                frames, xs = cache[(config.window, config.filtering)]
                inner = []
                for validation in train:
                    training = [i for i in train if i != validation]
                    trained = fit(config, [frames[i] for i in training], [xs[i] for i in training])
                    p, magnitude = predict_parameters(trained, xs[validation])
                    inner.append([metrics(frames[validation].y, decide(p, magnitude, post))["objective"] for post in POST])
                score = np.mean(inner, axis=0)
                index = int(score.argmax())
                ranked.append((score[index], config, POST[index]))
            score, config, post = max(ranked, key=lambda item: item[0])
            frames, xs = cache[(config.window, config.filtering)]
            trained = fit(config, [frames[i] for i in train], [xs[i] for i in train])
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
        y, prediction, stable = np.concatenate(ys), np.concatenate(predictions), np.concatenate(masks)
        pooled.append(dict(method=family, all=metrics(y, prediction), stable=metrics(y[stable], prediction[stable])))
        (out / "refinement.json").write_text(json.dumps(dict(folds=results, pooled=pooled), indent=2))
    print(json.dumps(pooled, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
