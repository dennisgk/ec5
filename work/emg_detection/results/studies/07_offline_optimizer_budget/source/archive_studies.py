"""Preserve source, configuration, logs, data hashes and predictions per study."""

from pathlib import Path
import hashlib
import json
import shutil

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"


def archive(name, evaluation, prefixes, log):
    destination = OUT / "studies" / name
    if destination.exists():
        print(f"Already preserved: {destination}")
        return
    destination.mkdir(parents=True)
    source = destination / "source"
    source.mkdir()
    for path in HERE.glob("*.py"):
        shutil.copy2(path, source / path.name)
    shutil.copy2(HERE / "requirements.txt", source / "requirements.txt")
    shutil.copy2(OUT / evaluation, destination / evaluation)
    prediction_dir = destination / "predictions"
    prediction_dir.mkdir()
    for prefix in prefixes:
        for path in OUT.glob(f"predictions_{prefix}*.csv"):
            shutil.copy2(path, prediction_dir / path.name)
    if (HERE / log).exists():
        shutil.copy2(HERE / log, destination / "execution.txt")
    manifest = {"study": name, "evaluation": evaluation, "data": {}, "source_sha256": {}}
    for path in sorted((HERE.parents[1] / "runs").glob("*.bin")):
        manifest["data"][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    for path in source.iterdir():
        manifest["source_sha256"][path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    (destination / "manifest.json").write_text(json.dumps(manifest, indent=2))
    print(f"Preserved {destination}")


if __name__ == "__main__":
    studies = [
        ("01_six_lightweight_families", "evaluation.json", ["rms_envelope", "time_domain_lda", "spectral_lda", "temporal_lda", "tiny_forest", "tiny_mlp"], "experiment.log"),
        ("02_filters_and_spectral_history", "refinement.json", ["rich_lda", "rich_mlp8", "small_boosted_trees"], "refine.log"),
        ("03_transition_training", "continuous.json", ["continuous_"], "continuous.log"),
        ("04_hierarchical_neutral_gate", "hierarchical.json", ["hierarchical_"], "hierarchical.log"),
        ("05_notch_width_and_network_capacity", "notch_study.json", ["notch_tuned_mlp"], "notch_study.log"),
        ("06_direction_balance", "direction_balance.json", ["direction_balanced_mlp"], "direction_balance.log"),
        ("07_offline_optimizer_budget", "long_fit.json", ["long_fit_balanced_mlp"], "long_fit.log"),
    ]
    for item in studies:
        if (OUT / item[1]).exists():
            archive(*item)
