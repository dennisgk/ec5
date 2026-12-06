"""Generate human-readable results and standalone scientific figures."""

from pathlib import Path
import csv
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"

NAMES = {
    "rms_envelope": "RMS envelope baseline",
    "time_domain_lda": "Time-domain LDA",
    "spectral_lda": "Spectral LDA",
    "temporal_lda": "Temporal LDA (no FFT)",
    "tiny_forest": "12 shallow random trees",
    "tiny_mlp": "8-neuron temporal network",
    "rich_lda": "Spectral/history LDA",
    "rich_mlp8": "8-neuron spectral/history network",
    "small_boosted_trees": "Shallow boosted trees",
    "continuous_lda": "Transition-trained LDA",
    "continuous_mlp8": "Transition-trained network (8)",
    "continuous_mlp12": "Transition-trained network (12)",
    "continuous_boosted": "Transition-trained boosted trees",
    "hierarchical_linear_gate": "Separate linear rest gate + 8-neuron direction",
    "hierarchical_tree_gate": "Separate tree rest gate + 8-neuron direction",
    "notch_tuned_mlp": "Notch-width/capacity-tuned network",
    "direction_balanced_mlp": "Direction-balanced network operating point",
    "long_fit_balanced_mlp": "Same network, longer offline optimization",
}


def active_correct(m):
    c = np.array(m["confusion"])
    return (c[0, 0]+c[2, 2])/(c[0].sum()+c[2].sum())


def weakest_state(p):
    m = p["all"]
    return min(m["extension_recall"], m["flexion_recall"], m["rest_recall"])


def predictions(method, run):
    separate = OUT / f"predictions_{method}_{run}.csv"
    if separate.exists():
        with separate.open() as file:
            rows = list(csv.DictReader(file))
    else:
        with (OUT / f"predictions_{method}.csv").open() as file:
            rows = [r for r in csv.DictReader(file) if r["held_out_run"] == run]
    return tuple(np.array([float(r[k]) for r in rows]) for k in ["time_s", "manual", "predicted"])


def main():
    studies = [json.loads((OUT / name).read_text()) for name in
               ["evaluation.json", "refinement.json", "continuous.json", "hierarchical.json",
                "notch_study.json", "direction_balance.json", "long_fit.json"] if (OUT/name).exists()]
    pooled = [p for study in studies for p in study["pooled"]]
    folds = [f for study in studies for f in study["folds"]]
    audit = json.loads((OUT / "audit.json").read_text())
    ranked = sorted(pooled, key=lambda p: (weakest_state(p), p["all"]["balanced_accuracy"]), reverse=True)
    winners = []
    for predicate in [lambda n: "lda" in n, lambda n: "mlp" in n, lambda n: "forest" in n or "boost" in n]:
        winners.append(next(p for p in ranked if predicate(p["method"])))
    best = ranked[0]
    lines = ["# EC5 EMG direction detection study", "",
        "Exploratory offline study. No firmware, motor control, or mobile application was changed.", "",
        "## Outcome and the 80% target", "",
        f"Across {len(pooled)} named pipeline variants, the most balanced operating point achieved "
        f"**{100*best['all']['balanced_accuracy']:.1f}% three-state balanced accuracy**, with "
        f"extension {100*best['all']['extension_recall']:.1f}%, flexion {100*best['all']['flexion_recall']:.1f}%, "
        f"and stopped {100*best['all']['rest_recall']:.1f}%. The full-timeline 80% target was **not consistently met**. "
        f"Settled-only balanced accuracy was {100*best['stable']['balanced_accuracy']:.1f}%, which must not be "
        "substituted for the full-timeline result. Longer offline optimization converged but did not materially "
        "improve the result or justify further increasing model size. This is a practical plateau in this study, "
        "not proof that 80% is mathematically impossible.", "",
        "## Data and target", "",
        "The target is the user's normalized desired command, not measured force or rad/s: "
        "negative = extension, zero = stopped, positive = flexion. Magnitude stays in [-1,1]. "
        "Every method has an explicit neutral state and an uncertainty gate.", "",
        "| Run | Seconds | EMG 0 samples | EMG 1 samples | Missing sequences | SD discarded |",
        "|---|---:|---:|---:|---:|---:|"]
    for a in audit:
        b0, b1 = a["boards"]
        lines.append(f"| {a['id']} | {a['duration_s']:.2f} | {b0['samples']} | {b1['samples']} | {b0['sequence_missing']+b1['sequence_missing']} | {a['sd_discarded']} |")
    lines += ["", "All files pass CRC, are finalized version-2 acquisition-clock recordings, and report no "
        "ADC clipping. Hardware gains are AD8231 16x / PGA 1x, high pass 20 Hz and low pass 450 Hz on both boards. "
        "Recorded software notch/ignore settings were not applied to the raw recording; each tested pipeline applies its own filters.", "",
        "## Validation and anti-overfitting measures", "",
        "- Hold out one ENTIRE run; train on the other two. Repeat for all three runs.",
        "- Choose window, filters, shrinkage/regularization, thresholds and smoothing using inner whole-run holdouts "
        "of those two training runs only. Feature selection/scaling are fitted inside each training fold.",
        "- Features use causal SOS filters and trailing windows. No filtfilt, centered smoothing, future interpolation, "
        "test-run gain fitting, label time shifting, absolute-time features, or random overlapping-window split.",
        "- Report ALL eligible timeline frames first, including starts, releases and sign reversals. "
        "The first 0.75 seconds of each run are fixed filter/window initialization, excluded consistently for all methods. "
        "A separate settled score excludes +/-300 ms around direction/rest changes; it is NOT the headline result.",
        "- Initial methods learn clear settled labels. The continuous variants also learn every training transition; "
        "the test timeline remains identical. Feature selection keeps 12 activity and 12 active-direction features.",
        "- These recordings have been inspected and used for multiple rounds of development. Nested CV prevents direct "
        "window leakage but cannot make this a pristine final test. Three short, nearby runs from one setup are not "
        "proof of performance after electrode movement, on another day, or on another person. A NEW recording after "
        "locking the pipeline is required to verify an 80% claim.", "",
        "Hyperparameter objective = three-state balanced accuracy - 0.5 * opposite-direction fraction during intended "
        "motion - 0.15 * motion fraction during intended rest. This prefers neutral to an unsupported wrong direction, "
        "but an always-neutral baseline scores only 33.3% balanced accuracy.", "",
        "## Results on held-out runs", "",
        "Recommendation order emphasizes the weakest of extension, flexion and stopped recall, so a model "
        "cannot win simply by detecting one direction well. Hyperparameters were selected inside training folds; "
        "the final direction-balance study additionally calibrates class bias using the weakest-state objective "
        "minus 0.25 times opposite-direction errors. Both operating points are retained.", "",
        "Active correct/opposite/neutral use all truly active frames; correctly stopped uses truly neutral frames. "
        "Balanced accuracy averages extension, stopped and flexion recall equally, preventing rest from dominating.", "",
        "| Technique | Three-state balanced | Extension recall | Flexion recall | Correctly stopped | Active direction correct | Opposite when active | Magnitude MAE | Settled balanced |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for p in ranked:
        m, s = p["all"], p["stable"]
        lines.append(f"| {NAMES[p['method']]} | {100*m['balanced_accuracy']:.1f}% | {100*m['extension_recall']:.1f}% | {100*m['flexion_recall']:.1f}% | {100*m['rest_recall']:.1f}% | {100*active_correct(m):.1f}% | {100*m['wrong_direction_active']:.1f}% | {m['magnitude_mae']:.3f} | {100*s['balanced_accuracy']:.1f}% |")
    lines += ["", "Magnitude MAE is on the normalized [-1,1] command and includes direction/neutral mistakes; "
        "it is not a motor-speed error in rad/s. Rest is never secretly excluded from the overall score.", "",
        "## Three distinct practical techniques", "",
        "1. **Linear discriminant control:** log RMS, MAV, waveform length, zero crossings, slope changes and "
        "recent envelope differences. Rich variants add a small FFT-band history. A 3-class linear discriminant "
        "produces extension/neutral/flexion probabilities; uncertainty returns neutral. Very small learned coefficient table.",
        "2. **Tiny neural control:** one hidden layer of 8, 12 or 16 tanh neurons. The input is a small set of causal "
        "EMG features, not raw long sequences, images, a transformer, or a recurrent network. It learns nonlinear "
        "relationships between frequency content and rising/falling activity. Neutral is a trained class plus a probability gate.",
        "3. **Shallow tree control:** either 12 depth-2/3/4 random trees, or 24/48 boosting rounds of depth-2 trees. "
        "This uses bounded threshold comparisons, not a large forest. Multiclass boosting has three trees per round; "
        "that cost is included, not hidden as a single tree.", "",
        "An RMS-only classifier and a static spectral classifier were tested as simpler comparisons. "
        "Their poor direction results are retained rather than presenting activity detection as direction detection.", "",
        "### Best member of each family", "",
        "| Family | Selected method | Balanced | Extension | Flexion | Stopped | Weaker direction |",
        "|---|---|---:|---:|---:|---:|---:|"]
    for p in winners:
        m = p["all"]
        lines.append(f"| {p['method']} | {NAMES[p['method']]} | {100*m['balanced_accuracy']:.1f}% | {100*m['extension_recall']:.1f}% | {100*m['flexion_recall']:.1f}% | {100*m['rest_recall']:.1f}% | {100*min(m['extension_recall'],m['flexion_recall']):.1f}% |")
    lines += ["", f"## Current best: {NAMES[best['method']]}", "",
        "| Held-out run | Window | Neurons | Filtering | Confidence | Probability smoothing | Balanced | Extension | Flexion | Stopped |",
        "|---|---:|---:|---|---:|---:|---:|---:|---:|---:|"]
    for f in [f for f in folds if f["method"] == best["method"]]:
        c, m = f["config"], f["all"]
        filtering = c.get("filtering", f"{c.get('high_pass',20)}-{c.get('low_pass',450)} Hz, 60 Hz Q={c.get('notch_q',30)}")
        lines.append(f"| {f['held_out']} | {c['window']} samples | {c.get('neurons','linear/tree')} | {filtering} | {f['confidence']} | {f['smoothing_s']} s | {100*m['balanced_accuracy']:.1f}% | {100*m['extension_recall']:.1f}% | {100*m['flexion_recall']:.1f}% | {100*m['rest_recall']:.1f}% |")
    lines += ["", "A 64/128-sample window contains 64/128 ms at nominal 1 kHz; decisions update every 20 ms. "
        "Filtering and causal smoothing add frequency-dependent/settling delay. Recent history features can use "
        "up to 1 s of PAST data, but do not wait for future data. An actual ESP32 runtime and control-latency "
        "benchmark has not been performed.", "",
        "## Important findings", "",
        "- EMG 0 increases in both labelled directions. After the fixed diagnostic filtering, EMG 1's median RMS "
        "changes relatively little between rest and the two active labels. This does not prove a sensor fault, but "
        "it explains why an opposing-amplitude threshold is weak. Shape/history carries more direction information.",
        "- Transition errors are substantially worse than settled errors. Manual input is desired intent, not "
        "measured joint velocity; human timing and BLE delivery, activation/relaxation dynamics and trailing-window "
        "latency still matter despite synchronized device timestamps.",
        "- Do not call a settled-only result '80% reliable continuously'. Do not call mostly-neutral output "
        "a high-quality direction detector. All failure categories and each run remain visible above.", "",
        "- A follow-up with more isolated extension/rest examples is more informative than continued searching "
        "for a lucky filter on the same three runs. Freeze a model and use evaluate_new.py on a NEW recording, "
        "without retraining or adjusting thresholds based on that recording's labels.", "",
        "## ESP32 feasibility", "",
        "The linear model needs roughly 3F+3 classifier floats, 2F normalization floats and a small magnitude "
        "regressor. A 24-input 8-neuron/3-output network has 227 classifier parameters (908 bytes float32); "
        "12 neurons have 339 (1,356 bytes), plus normalization, magnitude coefficients and DSP/history buffers. "
        "The notch-width study also allowed 16 neurons: 451 classifier parameters (1,804 bytes). "
        "Depth-2 multiclass boosting with 48 rounds has at most 144 seven-node trees (1,008 nodes), typically "
        "tens of KiB with simple C layouts. Feature processing may cost more than classification. FFT/history "
        "variants require only small 64/128/256-point transforms and short rolling histories. These are memory/" 
        "operation-count estimates, not measured firmware performance.", "",
        "`results/models/` contains baseline-family fold-specific coefficient exports plus explicitly marked "
        "full-data prototypes. `portable.py` checks array-only inference against scikit-learn; numerical float32 "
        "differences are recorded in evaluation.json. Full-data models are not the models used to generate held-out "
        "scores. Refined methods are reproduced by their Python scripts and per-fold configurations.", "",
        "The three recommended families also have numeric exports in `results/selected_models/`. "
        "`selected_model_checks.json` records exact array-only reproduction and float32 numerical checks; "
        "these checks cover classifier inference, not a full float32 DSP implementation or actual MCU timing. "
        "`evaluate_new.py` replays a frozen model without fitting. The replay of the held-out 5f684590 run "
        "matches the original recorded confusion matrix, including the neutral state.", "",
        "## Reproduce", "", "From work/emg_detection:", "", "```powershell",
        "python -m venv .venv", ".\\.venv\\Scripts\\python -m pip install -r requirements.txt",
        ".\\.venv\\Scripts\\python explore.py", ".\\.venv\\Scripts\\python experiment.py",
        ".\\.venv\\Scripts\\python refine.py", ".\\.venv\\Scripts\\python continuous.py",
        ".\\.venv\\Scripts\\python hierarchical.py", ".\\.venv\\Scripts\\python notch_study.py",
        ".\\.venv\\Scripts\\python balance_directions.py", ".\\.venv\\Scripts\\python archive_studies.py",
        ".\\.venv\\Scripts\\python converged_network.py",
        ".\\.venv\\Scripts\\python test_pipeline.py", ".\\.venv\\Scripts\\python report.py", "```", "",
        "Random seed is fixed at 490. Runs are loaded directly from ../../runs/*.bin. All processing code and "
        "generated artifacts stay under work/emg_detection. No ESP32 implementation was changed.", "",
        "## Primary references", "",
        "- Hudgins, Parker, Scott, 1993: [A New Strategy for Multifunction Myoelectric Control](https://www.researchgate.net/profile/Philip-Parker/publication/14731392_A_new_strategy_for_multifunction_myoelectric_control/links/0fcfd50d1c6e3310e2000000/A-new-strategy-for-multifunction-myoelectric-control.pdf): lightweight time-domain myoelectric features.",
        "- [Study of stability of time-domain features for electromyographic pattern recognition](https://pmc.ncbi.nlm.nih.gov/articles/PMC2881049/): original experimental work on efficient EMG features and their stability.",
        "- [Evaluating EMG Feature and Classifier Selection for Application to Partial-Hand Prosthesis Control](https://pmc.ncbi.nlm.nih.gov/articles/PMC5069722/): original comparison including time-domain features, LDA, and small neural classifiers.", ""]
    (OUT / "REPORT.md").write_text("\n".join(lines), encoding="utf-8")
    (OUT / "summary.json").write_text(json.dumps(dict(best=best, three_families=winners, ranked=ranked), indent=2))
    fig, ax = plt.subplots(figsize=(12, 9))
    ordered = sorted(pooled, key=lambda p:p["all"]["balanced_accuracy"])
    y = np.arange(len(ordered))
    ax.barh(y-.17, [100*p["all"]["balanced_accuracy"] for p in ordered], height=.32, label="Whole timeline")
    ax.barh(y+.17, [100*p["stable"]["balanced_accuracy"] for p in ordered], height=.32, label="Settled intervals only", color="#99c6dc")
    ax.set_yticks(y, [NAMES[p["method"]] for p in ordered])
    ax.axvline(80, ls="--", color="#b62424", label="80% target")
    ax.set_xlim(0, 100)
    ax.set_xlabel("Held-out three-state balanced accuracy (%)")
    ax.legend(loc="lower right")
    fig.tight_layout()
    fig.savefig(OUT / "all_methods_comparison.png", dpi=160)
    plt.close(fig)
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.5))
    for ax, p in zip(axes, winners):
        counts = np.array(p["all"]["confusion"])
        rates = counts/np.maximum(counts.sum(axis=1, keepdims=True), 1)
        ax.imshow(rates, vmin=0, vmax=1, cmap="Blues")
        for i in range(3):
            for j in range(3):
                ax.text(j, i, f"{rates[i,j]*100:.1f}%\n{counts[i,j]}", ha="center", va="center", color="white" if rates[i,j]>.55 else "black")
        ax.set_xticks(range(3), ["Extension", "Stopped", "Flexion"])
        ax.set_yticks(range(3), ["Extension", "Stopped", "Flexion"])
        ax.set_title(NAMES[p["method"]], fontsize=10)
        ax.set_xlabel("Predicted")
        ax.set_ylabel("Manual")
    fig.tight_layout()
    fig.savefig(OUT / "three_technique_confusions.png", dpi=160)
    plt.close(fig)
    for p in winners:
        fig, axes = plt.subplots(3, 1, figsize=(15, 8), sharey=True)
        for ax, a in zip(axes, audit):
            t, y, pred = predictions(p["method"], a["id"])
            ax.step(t, y, where="post", color="black", lw=1.5, label="Manual desired command")
            ax.plot(t, pred, color="#1386c8", lw=.85, label="Held-out model output")
            ax.set_ylim(-1.1, 1.1)
            ax.set_title(a["id"])
            ax.grid(alpha=.2)
            ax.legend(loc="upper right")
        axes[-1].set_xlabel("Device time (s)")
        fig.suptitle(NAMES[p["method"]])
        fig.tight_layout()
        fig.savefig(OUT / f"final_{p['method']}.png", dpi=160)
        plt.close(fig)
    print(json.dumps(dict(best=best, three_families=winners), indent=2))


if __name__ == "__main__":
    main()
