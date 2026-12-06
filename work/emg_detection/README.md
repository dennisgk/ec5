# Offline EMG detector experiments

Start with [results/REPORT.md](results/REPORT.md). The report separates extension,
stopped, and flexion performance, including the weaker direction. Primary scores
include transitions; settled-only scores are explicitly secondary.

All work here is Python/laptop analysis. No ESP32 firmware or motor operation is
part of this study. The three original recordings stay unchanged in `../../runs/`.

## Files

- `recordings.py`: checksum/layout validation and raw SD-file reader.
- `features.py`: causal filters, trailing EMG features, timestamp/gap checks.
- `detectors.py`, `experiment.py`: six initial small detector families, nested
  whole-run cross-validation, fold models and portable-array checks.
- `refine.py`: filter bands, spectral history, 24-feature selection and models.
- `continuous.py`: include onset/release/direction transitions in training.
- `hierarchical.py`: separate neutral/activity gate from direction detection.
- `notch_study.py`: vary 60 Hz notch width and select 8/16-neuron capacity inside
  training folds; save the full inner-search score grid.
- `balance_directions.py`: training-only class-bias calibration that emphasizes
  the weakest state rather than concealing an extension/flexion imbalance.
- `converged_network.py`: test a longer offline optimizer budget without growing
  the deployed network. Keep this result separate from the earlier fixed budget.
- `export_selected.py`, `portable.py`: export the three selected families as
  small numeric arrays and validate float64/float32 inference without scikit-learn.
- `evaluate_new.py`: apply a frozen selected model to new data without retraining.
- `test_pipeline.py`: corruption, causal feature invariance, neutral-state and
  held-out artifact checks.
- `report.py`: comparison report, all-method chart, three-family confusion
  matrices and prediction plots.
- `results/studies/`: preserved per-study source snapshots, configuration/results,
  prediction CSVs, execution output and input SHA-256 hashes. Snapshots are not
  overwritten. Restore a snapshot's source into this directory to rerun it;
  relative paths assume this location in the repository.

## Reproduce on Windows

```powershell
python -m venv .venv
.\.venv\Scripts\python -m pip install -r requirements.txt
.\.venv\Scripts\python explore.py
.\.venv\Scripts\python experiment.py
.\.venv\Scripts\python refine.py
.\.venv\Scripts\python continuous.py
.\.venv\Scripts\python hierarchical.py
.\.venv\Scripts\python notch_study.py
.\.venv\Scripts\python balance_directions.py
.\.venv\Scripts\python converged_network.py
.\.venv\Scripts\python archive_studies.py
.\.venv\Scripts\python report.py
.\.venv\Scripts\python export_selected.py
.\.venv\Scripts\python test_pipeline.py
```

Use a new results location/archive name before changing an experiment. Models
remain deliberately small. Training takes place on the laptop; resource estimates
do not substitute for timing an eventual C implementation on the ESP32.
