"""Inference from exported arrays only; no scikit-learn at deployment time.

This is a Python reference for a possible later C implementation, not firmware.
Float32 checks quantify numerical changes; they are not an ESP32 timing test.
"""

import numpy as np


def probabilities(artifact: dict, x: np.ndarray, float32: bool = False) -> np.ndarray:
    dtype = np.float32 if float32 else np.float64
    x = np.asarray(x, dtype=dtype)
    x = (x - np.asarray(artifact["feature_mean"], dtype=dtype)) / np.asarray(artifact["feature_scale"], dtype=dtype)
    if "trees" in artifact:
        p = np.zeros((len(x), 3), dtype=dtype)
        for tree in artifact["trees"]:
            features = tree["feature"]
            thresholds = np.asarray(tree["threshold"], dtype=dtype)
            values = np.asarray(tree["probability"], dtype=dtype)
            nodes = np.zeros(len(x), dtype=int)
            alive = np.ones(len(x), dtype=bool)
            while alive.any():
                rows = np.flatnonzero(alive)
                current = nodes[rows]
                leaves = np.array([features[n] < 0 for n in current])
                p[rows[leaves]] += values[current[leaves]]
                alive[rows[leaves]] = False
                rows = rows[~leaves]
                for row in rows:
                    node = nodes[row]
                    nodes[row] = tree["left"][node] if x[row, features[node]] <= thresholds[node] else tree["right"][node]
            # Next tree starts with fresh node indices, the output sums posteriors.
        return p / len(artifact["trees"])
    if "layers" in artifact:
        for number, layer in enumerate(artifact["layers"]):
            x = x @ np.asarray(layer["weights"], dtype=dtype) + np.asarray(layer["bias"], dtype=dtype)
            if number < len(artifact["layers"])-1:
                x = np.tanh(x)
        scores = x
    else:
        scores = x @ np.asarray(artifact["weights"], dtype=dtype).T + np.asarray(artifact["bias"], dtype=dtype)
    scores = scores-scores.max(axis=1, keepdims=True)
    p = np.exp(scores)
    return p/p.sum(axis=1, keepdims=True)
