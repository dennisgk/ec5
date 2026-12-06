"""Data-quality, label and spectral inspection; produces local PNG artifacts."""

from pathlib import Path
import json

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal

from features import extract, filtered
from recordings import load_run

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def main():
    output = HERE / "results"
    output.mkdir(exist_ok=True)
    runs = [load_run(p) for p in sorted((ROOT / "runs").glob("*.bin"))]
    (output / "audit.json").write_text(json.dumps([r.audit for r in runs], indent=2))
    fig, axes = plt.subplots(len(runs), 2, figsize=(16, 9))
    summaries = []
    for row, run in enumerate(runs):
        frames = extract(run)
        ax = axes[row, 0]
        for board in range(2):
            ax.plot(frames.t, frames.rms[:, board], label=f"EMG {board} RMS", lw=.8)
        ax.set_yscale("log")
        twin = ax.twinx()
        twin.step(run.manual_t, run.manual_y, where="post", color="black", alpha=.4, label="Manual")
        twin.set_ylim(-1.2, 1.2)
        ax.set_title(run.name)
        ax.set_ylabel("Causal 256-sample RMS (mV)")
        ax.legend(loc="upper left")
        ax = axes[row, 1]
        for board in range(2):
            frequency, power = signal.welch(run.values[board], fs=1000, nperseg=2048)
            ax.semilogy(frequency, power, label=f"EMG {board}", lw=.8)
        ax.set_xlim(0, 500)
        ax.set_ylabel("Raw PSD (mV²/Hz)")
        ax.legend()
        summary = {"run": run.name, "classes": {}}
        for label in [-1, 0, 1]:
            mask = (np.sign(frames.y) == label) & frames.stable
            summary["classes"][str(label)] = dict(
                frames=int(mask.sum()),
                rms_medians=np.median(frames.rms[mask], axis=0).tolist(),
                rms_ratio_median=float(np.median(frames.rms[mask, 0]/frames.rms[mask, 1])))
        summaries.append(summary)
    axes[-1, 0].set_xlabel("Device time (s)")
    axes[-1, 1].set_xlabel("Hz")
    fig.tight_layout()
    fig.savefig(output / "signal_inspection.png", dpi=160)
    (output / "class_inspection.json").write_text(json.dumps(summaries, indent=2))
    print(json.dumps(summaries, indent=2))


if __name__ == "__main__":
    main()
