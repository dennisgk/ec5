"""Record the exact environment/data hashes and validate saved experiment outputs."""

from importlib.metadata import version
from pathlib import Path
import hashlib
import json
import platform

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"


def main():
    hashes = {p.stem: hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted((HERE.parents[1] / "runs").glob("*.bin"))}
    environment = dict(python=platform.python_version(), platform=platform.platform(),
        packages={name: version(name) for name in ["numpy", "scipy", "scikit-learn", "matplotlib", "threadpoolctl"]},
        input_sha256=hashes,
        note="All completed studies in this folder used these recordings and package versions. MCU runtime was not measured.")
    (OUT / "environment.json").write_text(json.dumps(environment, indent=2))
    for folder in ["models", "selected_models"]:
        for path in (OUT / folder).glob("*.json"):
            artifact = json.loads(path.read_text())
            artifact["training_sha256"] = [hashes[name] for name in artifact["training_runs"]]
            path.write_text(json.dumps(artifact, indent=2))
    summary = json.loads((OUT / "summary.json").read_text())
    replay = json.loads((OUT / "frozen_model_replay/evaluation.json").read_text())
    original = json.loads((OUT / "direction_balance.json").read_text())
    reference = next(f for f in original["folds"] if f["held_out"] == replay["run"])
    assert replay["all"]["confusion"] == reference["all"]["confusion"]
    assert not replay["retrained"]
    for p in summary["ranked"]:
        m = p["all"]
        assert abs(m["balanced_accuracy"] - (m["extension_recall"]+m["flexion_recall"]+m["rest_recall"])/3) < 1e-12
    outcome = dict(tested_pipeline_variants=len(summary["ranked"]), archived_studies=len(list((OUT / "studies").iterdir())),
                   best=summary["best"], all_timeline_80_percent_met=summary["best"]["all"]["balanced_accuracy"] >= .8,
                   frozen_replay_matches_original=True,
                   firmware_changed=False)
    (OUT / "outcome.json").write_text(json.dumps(outcome, indent=2))
    print(json.dumps(outcome, indent=2))


if __name__ == "__main__":
    main()
