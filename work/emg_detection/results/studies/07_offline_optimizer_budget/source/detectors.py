"""Five small causal detector families, each with an explicit neutral state."""

from dataclasses import dataclass
import warnings

import numpy as np
from sklearn.discriminant_analysis import LinearDiscriminantAnalysis
from sklearn.ensemble import ExtraTreesClassifier
from sklearn.linear_model import Ridge
from sklearn.neural_network import MLPClassifier
from sklearn.exceptions import ConvergenceWarning
from sklearn.preprocessing import StandardScaler
from sklearn.utils.class_weight import compute_sample_weight

from features import Frames, HOP_SECONDS

CLASSES = np.array([-1, 0, 1])
FAMILIES = ["rms_envelope", "time_domain_lda", "spectral_lda", "temporal_lda", "tiny_forest", "tiny_mlp"]


def feature_matrix(frame: Frames, family: str) -> np.ndarray:
    if family == "rms_envelope":
        return np.log(np.maximum(frame.rms, 1e-6))
    if family == "time_domain_lda":
        return frame.td
    if family == "spectral_lda":
        return frame.spectral
    # Differences of past log-envelopes can distinguish rising/falling activity.
    # They require 25 historical feature frames, never future EMG or manual data.
    log_rms = np.log(np.maximum(frame.rms, 1e-6))
    temporal = []
    for seconds in [.10, .25, .50]:
        lag = round(seconds / HOP_SECONDS)
        previous = np.vstack([np.repeat(log_rms[:1], lag, axis=0), log_rms[:-lag]])
        temporal.append(log_rms-previous)
    return np.column_stack([frame.td, *temporal])


@dataclass(frozen=True)
class Config:
    family: str
    window: int
    regularization: float = .3
    depth: int = 3


def candidates(family: str) -> list[Config]:
    if family == "tiny_forest":
        return [Config(family, n, depth=d) for n in [128, 256, 512] for d in [2, 3, 4]]
    if family == "tiny_mlp":
        return [Config(family, n, regularization=r) for n in [128, 256] for r in [.1, 1.]]
    return [Config(family, n, regularization=r) for n in [128, 256, 512] for r in [.05, .3, .7]]


class Detector:
    def __init__(self, config: Config):
        self.config = config
        self.scaler = StandardScaler()
        if config.family == "tiny_forest":
            self.model = ExtraTreesClassifier(n_estimators=12, max_depth=config.depth,
                min_samples_leaf=40, max_features=1., class_weight="balanced", random_state=490,
                n_jobs=1)
        elif config.family == "tiny_mlp":
            self.model = MLPClassifier(hidden_layer_sizes=(8,), activation="tanh", solver="lbfgs",
                alpha=config.regularization, max_iter=600, tol=1e-4, random_state=490)
        else:
            self.model = LinearDiscriminantAnalysis(solver="lsqr", shrinkage=config.regularization,
                                                    priors=np.ones(3)/3)
        self.magnitude = {}
        self.converged = True

    def fit(self, frames: list[Frames]):
        x = np.vstack([feature_matrix(f, self.config.family)[f.stable] for f in frames])
        y = np.concatenate([f.y[f.stable] for f in frames])
        labels = np.sign(y).astype(int)
        x = self.scaler.fit_transform(x)
        if self.config.family == "tiny_mlp":
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter("always", ConvergenceWarning)
                self.model.fit(x, labels, sample_weight=compute_sample_weight("balanced", labels))
            self.converged = not any(issubclass(w.category, ConvergenceWarning) for w in caught)
        else:
            self.model.fit(x, labels)
        for direction in [-1, 1]:
            keep = labels == direction
            model = Ridge(alpha=20.)
            weights = compute_sample_weight("balanced", np.round(np.abs(y[keep])*4).astype(int))
            model.fit(x[keep], np.abs(y[keep]), sample_weight=weights)
            self.magnitude[direction] = model
        return self

    def probabilities(self, frame: Frames) -> np.ndarray:
        x = self.scaler.transform(feature_matrix(frame, self.config.family))
        return self.model.predict_proba(x)

    def predict(self, frame: Frames, confidence: float, smoothing: float) -> tuple[np.ndarray, np.ndarray]:
        p = self.probabilities(frame)
        if smoothing:
            alpha = 1-np.exp(-HOP_SECONDS/smoothing)
            smoothed = np.empty_like(p)
            previous = np.array([0., 1., 0.])
            for index, row in enumerate(p):
                previous = previous + alpha*(row-previous)
                smoothed[index] = previous
            p = smoothed
        best = p.argmax(axis=1)
        label = CLASSES[best].copy()
        label[p[np.arange(len(p)), best] < confidence] = 0
        x = self.scaler.transform(feature_matrix(frame, self.config.family))
        output = np.zeros(len(label))
        for direction in [-1, 1]:
            keep = label == direction
            if np.any(keep):
                output[keep] = direction*np.clip(self.magnitude[direction].predict(x[keep]), .05, 1.)
        return output, p

    def export(self) -> dict:
        out = dict(config=self.config.__dict__, classes=CLASSES.tolist(),
                   training_converged=self.converged,
                   feature_mean=self.scaler.mean_.tolist(), feature_scale=self.scaler.scale_.tolist(),
                   magnitude={str(k): dict(weights=v.coef_.tolist(), bias=float(v.intercept_))
                              for k, v in self.magnitude.items()})
        if self.config.family == "tiny_forest":
            out["trees"] = []
            for estimator in self.model.estimators_:
                tree = estimator.tree_
                out["trees"].append(dict(feature=tree.feature.tolist(), threshold=tree.threshold.tolist(),
                    left=tree.children_left.tolist(), right=tree.children_right.tolist(),
                    probability=tree.value[:, 0, :].tolist()))
        elif self.config.family == "tiny_mlp":
            out["layers"] = [dict(weights=w.tolist(), bias=b.tolist())
                             for w, b in zip(self.model.coefs_, self.model.intercepts_)]
            out["hidden_activation"] = "tanh"
        else:
            out["weights"] = self.model.coef_.tolist()
            out["bias"] = self.model.intercept_.tolist()
        return out


def metrics(y: np.ndarray, output: np.ndarray) -> dict:
    truth, prediction = np.sign(y).astype(int), np.sign(output).astype(int)
    matrix = np.zeros((3, 3), dtype=int)
    for a, b in zip(truth, prediction):
        matrix[a+1, b+1] += 1
    recall = np.diag(matrix) / np.maximum(matrix.sum(axis=1), 1)
    active = truth != 0
    resting = ~active
    wrong_direction = np.mean(prediction[active] == -truth[active]) if np.any(active) else 0.
    false_motion = np.mean(prediction[resting] != 0) if np.any(resting) else 0.
    return dict(frames=len(y), accuracy=float(np.mean(truth == prediction)),
        balanced_accuracy=float(recall.mean()), extension_recall=float(recall[0]),
        rest_recall=float(recall[1]), flexion_recall=float(recall[2]),
        active_direction_recall=float((recall[0]+recall[2])/2),
        wrong_direction_active=float(wrong_direction),
        neutral_when_active=float(np.mean(prediction[active] == 0)) if np.any(active) else 0.,
        false_motion_at_rest=float(false_motion), magnitude_mae=float(np.mean(np.abs(y-output))),
        active_magnitude_mae=float(np.mean(np.abs(y[active]-output[active]))) if np.any(active) else 0.,
        objective=float(recall.mean()-.5*wrong_direction-.15*false_motion), confusion=matrix.tolist())
