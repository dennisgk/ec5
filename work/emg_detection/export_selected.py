"""Export and verify the three recommended families as small numeric arrays.

Retrains the recorded outer-fold configurations, not new hyperparameters. These
remain held-out-fold models; no firmware is written and no hardware is accessed.
"""

from dataclasses import asdict
import json
import numpy as np
from scipy import signal
from threadpoolctl import threadpool_limits

from features import extract
from portable import probabilities
from recordings import load_run
from refine import HERE, ROOT, FILTERS, Config, bank, fit, predict_parameters
from notch_study import Config as NotchConfig
from balance_directions import output as balanced_output
from refine import decide


def export_model(trained):
    selector, scaler, model, magnitude, converged = trained
    artifact = dict(feature_indices=np.flatnonzero(selector.get_support()).tolist(),
                    feature_mean=scaler.mean_.tolist(), feature_scale=scaler.scale_.tolist(),
                    classes=[-1, 0, 1], training_converged=converged,
                    magnitude=dict(weights=magnitude.coef_.tolist(), bias=float(magnitude.intercept_)))
    if hasattr(model, "coefs_"):
        artifact["layers"] = [dict(weights=w.tolist(), bias=b.tolist())
                              for w, b in zip(model.coefs_, model.intercepts_)]
        artifact["hidden_activation"] = "tanh"
        count = sum(w.size+b.size for w, b in zip(model.coefs_, model.intercepts_))
        artifact["classifier_float32_bytes"] = count*4
    elif hasattr(model, "estimators_"):
        artifact["learning_rate"] = model.learning_rate
        artifact["base_scores"] = model._raw_predict_init(np.zeros((1, len(scaler.mean_))))[0].tolist()
        artifact["boosted_trees"] = []
        for stage in model.estimators_:
            for class_index, estimator in enumerate(stage):
                tree = estimator.tree_
                artifact["boosted_trees"].append(dict(feature=tree.feature.tolist(),
                    threshold=tree.threshold.tolist(), left=tree.children_left.tolist(),
                    right=tree.children_right.tolist(), value=tree.value[:, 0, 0].tolist(),
                    **{"class": class_index}))
        artifact["nodes"] = sum(len(t["feature"]) for t in artifact["boosted_trees"])
        artifact["estimated_classifier_bytes_32byte_node"] = 32*artifact["nodes"]
    else:
        artifact["weights"] = model.coef_.tolist()
        artifact["bias"] = model.intercept_.tolist()
        artifact["classifier_float32_bytes"] = (model.coef_.size+model.intercept_.size)*4
    artifact["normalization_float32_bytes"] = len(scaler.mean_)*8
    artifact["magnitude_float32_bytes"] = (magnitude.coef_.size+1)*4
    return artifact


def main():
    out = HERE / "results"
    summary = json.loads((out / "summary.json").read_text())
    studies = [json.loads((out / n).read_text()) for n in
               ["refinement.json", "continuous.json", "notch_study.json", "direction_balance.json", "long_fit.json"]
               if (out/n).exists()]
    folds = [f for study in studies for f in study["folds"]]
    runs = [load_run(p) for p in sorted((ROOT / "runs").glob("*.bin"))]
    folder = out / "selected_models"
    folder.mkdir(exist_ok=True)
    checks = []
    for winner in summary["three_families"]:
        method = winner["method"]
        for entry in [f for f in folds if f["method"] == method]:
            raw = entry["config"]
            is_notch = "notch_q" in raw
            config = NotchConfig(**raw) if is_notch else Config(**raw)
            hp, lp, q = (config.high_pass, config.low_pass, config.notch_q) if is_notch else (*FILTERS[config.filtering][:2], 30.)
            notch = True if is_notch else FILTERS[config.filtering][2]
            frames = [extract(r, config.window, notch, hp, lp, q) for r in runs]
            xs = [bank(f)[0] for f in frames]
            held = next(i for i, r in enumerate(runs) if r.name == entry["held_out"])
            train = [i for i in range(3) if i != held]
            continuous = method.startswith("continuous_") or is_notch
            trained = fit(config, [frames[i] for i in train], [xs[i] for i in train],
                training_stable=not continuous, direction_selection=continuous,
                neurons=config.neurons if is_notch else None,
                iterations=entry.get("optimizer_iterations", 700))
            artifact = export_model(trained)
            artifact.update(method=method, config=raw, confidence=entry["confidence"],
                            smoothing_s=entry["smoothing_s"],
                            training_runs=[runs[i].name for i in train], held_out_run=entry["held_out"],
                            feature_names=np.array(bank(frames[held])[1])[trained[0].get_support()].tolist(),
                            note="Out-of-run evaluation artifact, not a firmware implementation or final deployment model.")
            sos = signal.butter(2, [hp, lp], btype="bandpass", fs=1000, output="sos")
            if notch:
                for hz in [60, 120, 180]:
                    b, a = signal.iirnotch(hz, q if hz == 60 else 30., fs=1000)
                    sos = np.vstack([sos, signal.tf2sos(b, a)])
            artifact["filter_sos"] = sos.tolist()
            p, magnitude = predict_parameters(trained, xs[held])
            if "direction_bias" in entry:
                bias = entry["direction_bias"]
                artifact["layers"][-1]["bias"] = (np.array(artifact["layers"][-1]["bias"])+[bias, 0., -bias]).tolist()
                p *= np.exp([bias, 0., -bias])
                p /= p.sum(axis=1, keepdims=True)
                artifact["direction_bias_fused"] = bias
            actual = probabilities(artifact, xs[held])
            error = float(np.max(np.abs(actual-p)))
            if error > 1e-6:
                raise AssertionError((method, entry["held_out"], error))
            p32 = probabilities(artifact, xs[held], float32=True)
            check = dict(method=method, held_out=entry["held_out"],
                portable_float64_max_error=error,
                portable_float32_max_error=float(np.max(np.abs(p32-p))),
                float32_class_disagreements=int(np.sum(p32.argmax(axis=1) != p.argmax(axis=1))))
            checks.append(check)
            (folder / f"{method}_{entry['held_out']}.json").write_text(json.dumps(artifact, indent=2))
            print(json.dumps(check), flush=True)
    (out / "selected_model_checks.json").write_text(json.dumps(checks, indent=2))


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        main()
