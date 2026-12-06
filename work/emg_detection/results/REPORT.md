# EC5 EMG direction detection study

Exploratory offline study. No firmware, motor control, or mobile application was changed.

## Outcome and the 80% target

Across 18 named pipeline variants, the most balanced operating point achieved **77.1% three-state balanced accuracy**, with extension 75.9%, flexion 78.7%, and stopped 76.7%. The full-timeline 80% target was **not consistently met**. Settled-only balanced accuracy was 85.5%, which must not be substituted for the full-timeline result. Longer offline optimization converged but did not materially improve the result or justify further increasing model size. This is a practical plateau in this study, not proof that 80% is mathematically impossible.

## Data and target

The target is the user's normalized desired command, not measured force or rad/s: negative = extension, zero = stopped, positive = flexion. Magnitude stays in [-1,1]. Every method has an explicit neutral state and an uncertainty gate.

| Run | Seconds | EMG 0 samples | EMG 1 samples | Missing sequences | SD discarded |
|---|---:|---:|---:|---:|---:|
| 5f684590 | 102.27 | 102495 | 102537 | 0 | 0 |
| c049d6bf | 113.43 | 113482 | 113529 | 0 | 0 |
| c203e3ce | 110.93 | 111105 | 111152 | 0 | 0 |

All files pass CRC, are finalized version-2 acquisition-clock recordings, and report no ADC clipping. Hardware gains are AD8231 16x / PGA 1x, high pass 20 Hz and low pass 450 Hz on both boards. Recorded software notch/ignore settings were not applied to the raw recording; each tested pipeline applies its own filters.

## Validation and anti-overfitting measures

- Hold out one ENTIRE run; train on the other two. Repeat for all three runs.
- Choose window, filters, shrinkage/regularization, thresholds and smoothing using inner whole-run holdouts of those two training runs only. Feature selection/scaling are fitted inside each training fold.
- Features use causal SOS filters and trailing windows. No filtfilt, centered smoothing, future interpolation, test-run gain fitting, label time shifting, absolute-time features, or random overlapping-window split.
- Report ALL eligible timeline frames first, including starts, releases and sign reversals. The first 0.75 seconds of each run are fixed filter/window initialization, excluded consistently for all methods. A separate settled score excludes +/-300 ms around direction/rest changes; it is NOT the headline result.
- Initial methods learn clear settled labels. The continuous variants also learn every training transition; the test timeline remains identical. Feature selection keeps 12 activity and 12 active-direction features.
- These recordings have been inspected and used for multiple rounds of development. Nested CV prevents direct window leakage but cannot make this a pristine final test. Three short, nearby runs from one setup are not proof of performance after electrode movement, on another day, or on another person. A NEW recording after locking the pipeline is required to verify an 80% claim.

Hyperparameter objective = three-state balanced accuracy - 0.5 * opposite-direction fraction during intended motion - 0.15 * motion fraction during intended rest. This prefers neutral to an unsupported wrong direction, but an always-neutral baseline scores only 33.3% balanced accuracy.

## Results on held-out runs

Recommendation order emphasizes the weakest of extension, flexion and stopped recall, so a model cannot win simply by detecting one direction well. Hyperparameters were selected inside training folds; the final direction-balance study additionally calibrates class bias using the weakest-state objective minus 0.25 times opposite-direction errors. Both operating points are retained.

Active correct/opposite/neutral use all truly active frames; correctly stopped uses truly neutral frames. Balanced accuracy averages extension, stopped and flexion recall equally, preventing rest from dominating.

| Technique | Three-state balanced | Extension recall | Flexion recall | Correctly stopped | Active direction correct | Opposite when active | Magnitude MAE | Settled balanced |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Direction-balanced network operating point | 77.1% | 75.9% | 78.7% | 76.7% | 77.2% | 8.9% | 0.169 | 85.5% |
| Same network, longer offline optimization | 77.0% | 75.6% | 78.6% | 76.7% | 77.0% | 8.9% | 0.169 | 85.3% |
| Transition-trained network (12) | 77.0% | 71.9% | 80.8% | 78.3% | 76.1% | 9.0% | 0.170 | 85.9% |
| Notch-width/capacity-tuned network | 77.1% | 70.6% | 82.0% | 78.7% | 76.0% | 9.0% | 0.168 | 85.3% |
| Transition-trained network (8) | 76.1% | 69.9% | 79.8% | 78.7% | 74.7% | 9.9% | 0.173 | 84.9% |
| 8-neuron spectral/history network | 74.4% | 69.9% | 78.3% | 74.9% | 73.9% | 10.4% | 0.181 | 84.8% |
| 8-neuron temporal network | 73.1% | 68.5% | 76.6% | 74.4% | 72.4% | 12.4% | 0.196 | 83.5% |
| Transition-trained LDA | 73.1% | 66.0% | 77.8% | 75.6% | 71.7% | 10.1% | 0.191 | 80.9% |
| Transition-trained boosted trees | 74.6% | 65.5% | 78.3% | 80.1% | 71.7% | 9.5% | 0.175 | 83.1% |
| Temporal LDA (no FFT) | 70.1% | 64.8% | 75.4% | 70.0% | 69.9% | 10.1% | 0.210 | 76.9% |
| Spectral/history LDA | 71.2% | 63.6% | 77.9% | 72.2% | 70.5% | 10.5% | 0.198 | 80.6% |
| Shallow boosted trees | 71.7% | 62.9% | 75.3% | 76.9% | 68.9% | 9.2% | 0.180 | 79.6% |
| Separate tree rest gate + 8-neuron direction | 74.3% | 62.6% | 81.7% | 78.6% | 71.7% | 8.8% | 0.193 | 83.4% |
| Separate linear rest gate + 8-neuron direction | 72.3% | 75.4% | 83.2% | 58.4% | 79.1% | 9.1% | 0.242 | 80.7% |
| 12 shallow random trees | 64.6% | 52.4% | 67.7% | 73.8% | 59.7% | 10.3% | 0.217 | 71.7% |
| Time-domain LDA | 52.0% | 29.7% | 43.6% | 82.6% | 36.4% | 9.8% | 0.227 | 55.1% |
| Spectral LDA | 57.5% | 26.4% | 64.8% | 81.3% | 44.8% | 17.1% | 0.233 | 62.7% |
| RMS envelope baseline | 41.3% | 5.8% | 34.5% | 83.7% | 19.6% | 8.7% | 0.252 | 40.4% |

Magnitude MAE is on the normalized [-1,1] command and includes direction/neutral mistakes; it is not a motor-speed error in rad/s. Rest is never secretly excluded from the overall score.

## Three distinct practical techniques

1. **Linear discriminant control:** log RMS, MAV, waveform length, zero crossings, slope changes and recent envelope differences. Rich variants add a small FFT-band history. A 3-class linear discriminant produces extension/neutral/flexion probabilities; uncertainty returns neutral. Very small learned coefficient table.
2. **Tiny neural control:** one hidden layer of 8, 12 or 16 tanh neurons. The input is a small set of causal EMG features, not raw long sequences, images, a transformer, or a recurrent network. It learns nonlinear relationships between frequency content and rising/falling activity. Neutral is a trained class plus a probability gate.
3. **Shallow tree control:** either 12 depth-2/3/4 random trees, or 24/48 boosting rounds of depth-2 trees. This uses bounded threshold comparisons, not a large forest. Multiclass boosting has three trees per round; that cost is included, not hidden as a single tree.

An RMS-only classifier and a static spectral classifier were tested as simpler comparisons. Their poor direction results are retained rather than presenting activity detection as direction detection.

### Best member of each family

| Family | Selected method | Balanced | Extension | Flexion | Stopped | Weaker direction |
|---|---|---:|---:|---:|---:|---:|
| continuous_lda | Transition-trained LDA | 73.1% | 66.0% | 77.8% | 75.6% | 66.0% |
| direction_balanced_mlp | Direction-balanced network operating point | 77.1% | 75.9% | 78.7% | 76.7% | 75.9% |
| continuous_boosted | Transition-trained boosted trees | 74.6% | 65.5% | 78.3% | 80.1% | 65.5% |

## Current best: Direction-balanced network operating point

| Held-out run | Window | Neurons | Filtering | Confidence | Probability smoothing | Balanced | Extension | Flexion | Stopped |
|---|---:|---:|---|---:|---:|---:|---:|---:|---:|
| 5f684590 | 64 samples | 16 | 20-450 Hz, 60 Hz Q=6.0 | 0.5 | 0.06 s | 79.3% | 83.5% | 76.7% | 77.5% |
| c049d6bf | 64 samples | 16 | 20-450 Hz, 60 Hz Q=30.0 | 0.5 | 0.06 s | 76.6% | 77.8% | 81.6% | 70.5% |
| c203e3ce | 64 samples | 16 | 20-450 Hz, 60 Hz Q=15.0 | 0.5 | 0.06 s | 75.1% | 66.0% | 77.4% | 81.9% |

A 64/128-sample window contains 64/128 ms at nominal 1 kHz; decisions update every 20 ms. Filtering and causal smoothing add frequency-dependent/settling delay. Recent history features can use up to 1 s of PAST data, but do not wait for future data. An actual ESP32 runtime and control-latency benchmark has not been performed.

## Important findings

- EMG 0 increases in both labelled directions. After the fixed diagnostic filtering, EMG 1's median RMS changes relatively little between rest and the two active labels. This does not prove a sensor fault, but it explains why an opposing-amplitude threshold is weak. Shape/history carries more direction information.
- Transition errors are substantially worse than settled errors. Manual input is desired intent, not measured joint velocity; human timing and BLE delivery, activation/relaxation dynamics and trailing-window latency still matter despite synchronized device timestamps.
- Do not call a settled-only result '80% reliable continuously'. Do not call mostly-neutral output a high-quality direction detector. All failure categories and each run remain visible above.

- A follow-up with more isolated extension/rest examples is more informative than continued searching for a lucky filter on the same three runs. Freeze a model and use evaluate_new.py on a NEW recording, without retraining or adjusting thresholds based on that recording's labels.

## ESP32 feasibility

The linear model needs roughly 3F+3 classifier floats, 2F normalization floats and a small magnitude regressor. A 24-input 8-neuron/3-output network has 227 classifier parameters (908 bytes float32); 12 neurons have 339 (1,356 bytes), plus normalization, magnitude coefficients and DSP/history buffers. The notch-width study also allowed 16 neurons: 451 classifier parameters (1,804 bytes). Depth-2 multiclass boosting with 48 rounds has at most 144 seven-node trees (1,008 nodes), typically tens of KiB with simple C layouts. Feature processing may cost more than classification. FFT/history variants require only small 64/128/256-point transforms and short rolling histories. These are memory/operation-count estimates, not measured firmware performance.

`results/models/` contains baseline-family fold-specific coefficient exports plus explicitly marked full-data prototypes. `portable.py` checks array-only inference against scikit-learn; numerical float32 differences are recorded in evaluation.json. Full-data models are not the models used to generate held-out scores. Refined methods are reproduced by their Python scripts and per-fold configurations.

The three recommended families also have numeric exports in `results/selected_models/`. `selected_model_checks.json` records exact array-only reproduction and float32 numerical checks; these checks cover classifier inference, not a full float32 DSP implementation or actual MCU timing. `evaluate_new.py` replays a frozen model without fitting. The replay of the held-out 5f684590 run matches the original recorded confusion matrix, including the neutral state.

## Reproduce

From work/emg_detection:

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
.\.venv\Scripts\python archive_studies.py
.\.venv\Scripts\python converged_network.py
.\.venv\Scripts\python test_pipeline.py
.\.venv\Scripts\python report.py
```

Random seed is fixed at 490. Runs are loaded directly from ../../runs/*.bin. All processing code and generated artifacts stay under work/emg_detection. No ESP32 implementation was changed.

## Primary references

- Hudgins, Parker, Scott, 1993: [A New Strategy for Multifunction Myoelectric Control](https://www.researchgate.net/profile/Philip-Parker/publication/14731392_A_new_strategy_for_multifunction_myoelectric_control/links/0fcfd50d1c6e3310e2000000/A-new-strategy-for-multifunction-myoelectric-control.pdf): lightweight time-domain myoelectric features.
- [Study of stability of time-domain features for electromyographic pattern recognition](https://pmc.ncbi.nlm.nih.gov/articles/PMC2881049/): original experimental work on efficient EMG features and their stability.
- [Evaluating EMG Feature and Classifier Selection for Application to Partial-Hand Prosthesis Control](https://pmc.ncbi.nlm.nih.gov/articles/PMC5069722/): original comparison including time-domain features, LDA, and small neural classifiers.
