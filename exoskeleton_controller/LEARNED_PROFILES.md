# Learned Double EMG profiles

Config in BrachiFlex now offers **Double EMG Learned LDA**, **Double EMG Learned
Neural**, and **Double EMG Learned Trees** alongside the existing Fourier types.
It also offers **Double EMG Neural Hold (experimental)**, a separate two-hidden-
layer prototype trained with the latest `c021b833.bin` recording emphasized.
The original three models are preserved. The new profile fits that training
recording closely but has weak withheld-section direction recall; it must not
be described as a reliable fix for unseen holds/movements. See the detailed
[latest-session results](../work/emg_detection/results/latest_c021b833/REPORT.md).
**Double EMG Neural 0001** is a separate fifth model trained only on
`0001_0a257dc1.bin`. It uses 8 hidden neurons, 128-sample windows, 120 ms
posterior smoothing and the user-confirmed 70.9–152 Hz hardware cutoffs. See
[its study](../work/emg_detection/results/0001_only_v1/REPORT.md) and
[installation details](../work/emg_detection/results/0001_only_v1/INSTALLATION.md).
The neural model was the strongest direction-balanced model in the offline study.
All three use both EMGs and distinguish extension, neutral, and flexion.

Create and save a profile, preview it in Signals with **Plot Detection**, then
select it in Auto. Calibration and explicit Enable auto are still required.
Saving a profile never enables the motor. Editing a saved profile takes effect
when it is next applied. Existing Single/Double Fourier profiles remain compatible.

Each learned profile has two signed settings, in motor rad/s:

- **Flexion maximum velocity**: 0 to +50.
- **Extension minimum velocity**: −50 to 0.

Both default to zero. The inferred command is bounded to −1…+1. A command of
+0.5 maps to half the flexion limit; −0.5 maps to half the extension limit.
Neutral or insufficient classification confidence maps to zero. The existing
Auto controller integrates the requested velocity into its bounded angle target
and holds that target in neutral. Stop, encoder freshness, CAN faults, ratio,
direction, maximum angle, and recovery behavior remain in the position-control
path. Invalid/stale detector data do not advance the target.

## Processing

Models and preprocessing execute on the HP core. LP acquisition is unchanged.
No samples or inference requests need to travel over BLE for Auto to work.
Plot subscriptions are optional and do not select or enable a motor mode.

The original models were trained with amplifier gain 16, ADC PGA gain 1, hardware high-pass
20 Hz and low-pass 450 Hz. These settings are applied to both boards and are
fixed for learned profiles. The firmware rejects direct hardware gain/cutoff
edits while a learned profile is applied. Stop the profile first to change them.
Neural 0001 instead applies high-pass 70.9 Hz and low-pass 152 Hz on both boards;
amplifier/PGA gains remain 16/1. This follows the user's confirmation; its source
recording's contradictory 20/450 Hz saved metadata remains documented in the study.
Software filtering is a causal second-order Butterworth bandpass at 20–450 Hz
followed by 60/120/180 Hz notches. The neural model uses Q15 at 60 Hz; others use
Q30. The harmonic notches use Q30. No centered/future-data filtering is used.

Every 20 ms, trailing 64-sample (neural) or 128-sample (LDA/trees) windows produce
time-domain, frequency-band, inter-channel and causal history features. Each
model uses 24 selected features. LDA is a linear classifier, neural has 16 tanh
hidden units, and boosted trees use 48 rounds of depth-two trees. A small linear
regressor estimates magnitude. Class posteriors use a 60 ms exponential smoother
and minimum confidence 0.5. The neutral class provides the no-movement zone.
There is a 750 ms acquisition/filter warm-up before the first decision.

All coefficients are constant flash data. One static 11,936-byte workspace is
shared by the selected model; changing models does not allocate another engine.
Per-record filtering and frame processing allocate no heap memory. Sequence gaps,
non-finite samples, timestamp discontinuities and excessive backlog invalidate
the detector and restart its warm-up. Published decisions expire after 150 ms
without an update. Both boards must remain active and configured.

Optional filtered/integration/Fourier graphs use the learned filters' output.
Their display settings do not change the detector's trained features. Detection
shows the signed normalized command and mapped velocity once, rather than two
independent per-board FFT decisions. Record continues to accept the original
Double EMG raw profiles only.

**Refresh detector timing** on Auto explicitly retrieves readiness, frames since
reset, maximum feature/inference frame time in microseconds, and reset count.
It does not poll continuously. Timing needs measurement on the actual ESP32;
desktop replay timings are not MCU performance measurements.

## Wire/storage compatibility

Profile versions 1–3 are unchanged. Versions 4, 5 and 6 mean learned LDA, neural,
and trees, respectively. Version 7 is Neural Hold (experimental), using the same
compact layout. Multibyte fields are little-endian, encoded explicitly:
Version 8 selects Neural 0001, also with the same compact layout.

| Field | Encoding |
| --- | --- |
| Version | u8 |
| UTF-8 name byte length | u8, 1–32 |
| Name | exact length UTF-8 bytes |
| Flexion maximum | i16, tenths rad/s, 0…500 |
| Extension minimum | i16, tenths rad/s, −500…0 |
| Maximum elbow angle | f32, degrees, greater than 0 and at most 180 |
| Resend hardware parameters | u8 boolean |
| Resend interval | u16, milliseconds, at least 100 |

No model weights are stored on SD. Firmware and mobile application must both be
updated for versions 4–8. BLE command 19 has an empty payload and returns kind
(u8), ready (u8), frames (u32), maximum frame microseconds (u32), resets (u32).
This 14-byte result fits the existing command/result transport.

## Reproducibility and limits

`work/emg_detection/prepare_firmware_models.py` fits the deployment prototypes
using all three recordings and writes readable C constants plus JSON artifacts
under `results/firmware_models`. These full-data fits are not an independent
validation set. The earlier whole-run held-out studies and their predictions
remain archived. Their accuracy does not guarantee matching performance with
new electrode placement, sessions, or people.

`tests/run-tests.cmd` checks the portable C engine, signed velocity mapping,
discontinuity handling, all three C/Rust profile formats and existing controls.
`work/emg_detection/validate_firmware.py` replays all three original recordings
through the actual C code and compares all features, posteriors and commands to
the independent Python pipeline. The report and comparison files are preserved
in `results/firmware_validation`. All 48,654 replay decisions matched Python's
extension/neutral/flexion choices. This checks the port, not generalization.

The Windows release executable and ESP-IDF firmware were built locally. Neither
flashing nor physical motor/EMG testing is performed by these scripts.

## Experimental hold model

Model 4 uses 24 inputs → 16 tanh neurons → 8 tanh neurons → 3 classes. It uses
128-sample windows and the same five causal filters as the original neural model
(60 Hz Q15). It updates every 20 ms, with confidence 0.55 and a 60 ms posterior
smoother. It retains the 750 ms warm-up and the existing freshness/gap handling.
The model has 2,252 bytes of classifier coefficients, plus normalization and
magnitude coefficients. No inference allocation or additional LP work is added.

`prepare_hold_model.py` includes all four recordings, with latest-session sample
weight 12, weighted class balancing and neutral multiplier 1.25. Feature selection,
scaling and magnitude estimation are trained consistently with those weights.
The deployment fit uses all samples; the separately saved chronological holdout
study excludes its test intervals and a two-second surrounding training embargo.
Training-fit percentages must not be reported as held-out reliability.

`generate_model_c.py --models work/emg_detection/results/hold_firmware_models
--output exoskeleton_controller/main/learned_models.c` emits all four model tables.
The original `prepare_firmware_models.py` remains the historical three-model fit;
running it replaces the generated tables with that three-model set. Firmware
rejects profiles for a model absent from the linked table rather than indexing
outside it. Model weights and graphs remain under their respective study folders.

## Neural 0001

Profile version 8 selects model kind 5, named **Double EMG Neural 0001** in the
mobile app. It uses the full-data refit of the selected 24→8→3 tanh network,
confidence 0.5, a 120 ms posterior time constant and the usual 20 ms decision
interval. Its 128-sample feature/DSP pipeline otherwise matches the training
study, including the separate software 20–450 Hz bandpass and 60/120/180 Hz notches.
Hardware cutoffs are the confirmed 70.9/152 Hz, not the software bandpass limits.
Both gains, freshness/gap handling, velocity mapping and Auto angle protections
remain as before. Velocity caps default to zero and must be set explicitly.

`prepare_0001_install.py` copies models 1–4 unchanged and packages the trained
0001-only artifact as model 5 in `results/0001_firmware_models`. Run
`generate_model_c.py` with that directory to reproduce the current five-model
tables. The generator derives smoothing coefficients from each model's own
time constant, preserving the older models' 60 ms response.

The selected pre-test model scored 79.2% balanced accuracy on the untouched last
20% of the same recording (extension 63.4%, neutral 81.7%, flexion 92.5%). The
installed full-data refit is a different fit, and those test scores must not be
claimed as an independent-session measurement of it. All predictions and models
are preserved. Portable C replay of this refit agrees with Python's direction/
neutral choices on 100% of the recording's 18,688 decision frames.

## Trees Other

**Double EMG Trees Other** is model kind 6 / profile version 13 (legacy versions 9/11 are readable). It uses the
full-data refit from all eleven files in `runs/other`. Models 1-5 and existing
saved profiles remain available. Both EMGs use amplifier 4x, ADC PGA 4x and
hardware cutoffs 20-450 Hz, matching these recordings.

The fixed causal pipeline uses a 128-sample window every 20 ms, software
20-450 Hz filtering, 60/120/180 Hz notches (60 Hz Q15), 100 ms feature smoothing,
192 shallow boosted trees and 60 ms posterior smoothing with a 0.5 gate.
Feature histories remain unsmoothed; the resulting 78 features are smoothed
before selecting and normalizing the model's 24 inputs. Filter discontinuities,
profile changes and reset clear this additional state. It adds 312 bytes to
the detector state and about 45 KiB of classifier tables. No dynamic allocation
or network round trips are used for detection.

The classifier distinguishes extension / neutral / flexion. Motor speed is now
graded by the smoothed confidence for the winning direction. Flexion and
extension each have a saved confidence threshold (default 50%, adjustable
0-99.9%). First compute `x = clamp((confidence-threshold)/(1-threshold), 0, 1)`;
then use a normalized logistic S-curve of steepness 8:
`speed_fraction = (sigmoid(8*(x-0.5))-sigmoid(-4))/(sigmoid(4)-sigmoid(-4))`.
The threshold gives exactly zero speed; 100% gives exactly full speed. Halfway
between the threshold and 100% gives half speed. With a 50% threshold, 62.5%
confidence gives about 10.5% speed, 75% gives 50%, and 87.5% gives 89.5%.
Extension scales the configured negative velocity,
flexion scales the positive velocity, and neutral produces zero. Below the
threshold motion remains disabled. This is a confidence-based speed heuristic,
not a learned estimate of contraction strength or calibrated probability.
Both velocity limits default to zero and must be set before testing.
Save a profile of this type, select it on Auto, and enable Auto using the
existing calibration and maximum-angle controls.

The selected earlier nine-file fit scored 75.9% balanced accuracy on the two
reserved recordings: extension 74.9%, neutral 74.2%, flexion 78.7%. It still
predicted movement during 25.8% of labelled neutral time. These scores describe
the earlier evaluation fit; the deployed all-file refit has no independent
test score. This is a testable candidate, not a claim of reliable intent control.

To reproduce all six tables, run `prepare_other_install.py` followed by
`generate_model_c.py --models work/emg_detection/results/other_firmware_models
--output exoskeleton_controller/main/learned_models.c` from the EC5 directory.
The source model, hashes and C/Python replay reports are saved in
`work/emg_detection/results/other_firmware_models` and
`work/emg_detection/results/other_firmware_validation`.

## Neural Other

**Double EMG Neural Other** is model kind 7 / profile version 14 (legacy versions 10/12 are readable). It adds the
small network from the same `runs/other` comparison, alongside Trees Other.
Its 24 normalized inputs feed 16 tanh neurons and three output classes. The
classifier coefficients occupy about 1.8 KiB. Hardware settings, causal DSP,
100 ms feature smoothing, 60 ms posterior smoothing, freshness handling and
angle protections match Trees Other.

This profile uses the same sigmoid velocity mapping and independent saved
flexion/extension confidence thresholds as Trees Other. Defaults remain 50%.
Neutral stops. This is a confidence-based heuristic, not measured contraction
strength. Set the positive flexion and negative extension velocity limits.

The model configuration was selected by whole-recording development validation:
extension 76.0%, neutral 79.5%, flexion 80.3%, balanced 78.6%. These are validation
scores, not an independent test score of the deployment fit. The deployed fit
uses all eleven recordings; no new held-out performance claim is made.

Run `prepare_neural_other_install.py`, then `generate_model_c.py --models
work/emg_detection/results/other_neural_firmware_models --output
exoskeleton_controller/main/learned_models.c` to reproduce all seven models.
Models 1-6 are copied without changing their coefficients or output settings.
The new fit and selection are retained in `results/other_neural_v1`; C/Python
replay checks are under `results/other_neural_firmware_validation`.

Profile wire versions 11/12 retain the learned profile's eleven-byte settings
tail and append two little-endian uint16 thresholds: flexion, then extension,
in per-mille units (0-999). Versions 4-10 default these fields to 500. Existing
saved profiles remain readable; saving Trees/Neural Other writes the new format.
Changing thresholds requires Save and reapplying the profile through the
existing controls. The HP processing task installs thresholds with the model's
generation and preserves them across sample-discontinuity resets. No LP changes
or new networking traffic are involved.

### Encoder-dependent confidence thresholds

Both Other profiles offer **Use encoder angle for confidence thresholds**.
With it disabled, the existing fixed thresholds apply. With it enabled, each
direction has a threshold at calibrated 0 degrees and at the profile's Maximum
angle. Suggested endpoints default to flexion 40% -> 70% and extension 70% -> 40%.
All four are editable from 0-99.9%. The encoder's measured elbow angle includes
the existing calibration zero, motor-to-elbow ratio, direction and unwrapping;
this does not use the requested target angle.

`fraction = clamp(measured_angle / profile_maximum_angle, 0, 1)`
`threshold = threshold_at_zero + fraction * (threshold_at_maximum - threshold_at_zero)`

For a 120-degree maximum, the suggested defaults give both directions 55% at
60 degrees. At 110 degrees flexion requires 67.5% and extension requires 42.5%.
Angles outside 0..Maximum clamp to the nearest endpoint. The sigmoid speed
curve then starts at this interpolated threshold; neutral still stops.

The HP task updates thresholds at each due 20 ms classification frame, using
the calibrated encoder maintained by the motor task. No LP or transport changes
are needed. If calibration is missing, encoder feedback is over 100 ms old, or
position is invalid, the learned decision becomes unavailable and detection
preview emits zero while acquisition and inference continue. Existing Auto
freshness, angle limits and recovery protections still apply.

Saving these profiles now writes versions 13/14. The previous 15-byte learned
settings tail is followed by one enabled byte and four little-endian uint16
per-mille endpoints: flexion-zero, flexion-maximum, extension-zero,
extension-maximum. Previous versions remain readable with angle mode disabled.
Save and reapply to activate edits; profile saving alone never enables motion.

## Dual Neural and Dual Neural Neutral Priority

Two additional profile types deploy the tested independent-head candidates:

- **Double EMG Dual Neural**, model 8 / profile version 15: sigmoid-gated
  flexion strength minus sigmoid-gated extension strength.
- **Double EMG Dual Neural Neutral Priority**, model 9 / profile version 16:
  the same output with the tested three-consecutive-frame onset gate. A candidate
  must reach 5% normalized command with the same sign for three 20 ms decisions.
  Weak/neutral input stops immediately; reversal starts a fresh confirmation.

Each direction is a separate 24-input, 16-tanh-neuron, one-sigmoid-output network.
Both networks were trained with neutral and the opposite direction as negatives.
The full-data coefficients are shared between both profile types in flash;
the two networks together require about 3.3 KiB of coefficients, not two copies
per profile. No allocation, transport call or external ML library is used for
inference. The existing static DSP state and sampling/feature histories are reused.

Both use amplifier 4x / ADC PGA 4x, hardware 20-450 Hz, 128-sample windows every
20 ms, Q15 at 60 Hz plus 120/180 Hz notches, 100 ms feature smoothing, and 20 ms
independent head smoothing. Their trained default thresholds are extension 25%
and flexion 40%. The UI installs those defaults when selecting either type.
User-edited thresholds and optional encoder-dependent endpoints remain supported.
Changing those settings changes the operating point from the tested defaults.
The signed command is mapped through the profile's existing flexion/extension
velocity limits; limits default to zero and must be set for movement.

The confidence graph shows independent extension and flexion scores. The third
line is explicitly **Neutral (derived)**, defined as `1 - abs(gated_command)`
after onset confirmation. It is diagnostic evidence of inactivity, not a learned
neutral probability. These three values deliberately need not sum to one.

In exploratory evaluation of earlier nine-file fits, Dual Neural scored 78.4%
balanced accuracy, but only 63.8% exact-zero neutral time. Neutral Priority scored
77.6% balanced and 77.4% exact-zero neutral time. Its extension/flexion recalls
were 75.8%/79.5%. All eleven files train the deployment refit; these evaluation
scores are not an independent accuracy claim for that later refit.

Versions 15/16 use the same 24-byte settings tail as versions 13/14. Both the
firmware and mobile app support versions 1-16; existing profiles are preserved.
Auto calibration, maximum-angle protection, ownership and freshness behavior are
unchanged. Save and explicitly enable Auto to use a new profile.

`prepare_dual_install.py` packages models 1-9 in `results/dual_firmware_models`.
Use that directory with `generate_model_c.py` to reproduce current C tables.
`validate_dual_firmware.py` replays the recordings through the actual C detector,
checking features, independent heads, derived neutral, signed commands and onset
against Python. Reports are saved in `results/dual_firmware_validation`.

## On-arm dual models

Models 10/11 are additional types trained only on the six `runs/onarm` recordings:
**Double EMG On-Arm Dual Neural** (profile version 17) and **Double EMG On-Arm
Neutral Priority** (version 18). Models 1-9 and their coefficients remain intact.
These models use two separate 24-neuron tanh networks with sigmoid outputs,
100 ms feature smoothing and 20 ms independent head smoothing. Basic output is
the gated strength difference; Neutral Priority adds the same three-frame, 5%
minimum-command onset rule. Both share one new coefficient bank in flash.

Hardware remains amplifier 4x / ADC PGA 4x and 20-450 Hz. Their selected default
thresholds are extension 25% and flexion 40%. Existing velocity limits, confidence
graphs, calibration, encoder-dependent threshold options and Auto controls apply.
New velocity limits default to zero and must be set before movement is possible.

Selection compares seven network/regularization settings with four whole-file
validation folds on recordings 0016-0019. Complete files 0020/0021 remain reserved
until settings are locked. Basic/priority final balanced scores are 82.2%/81.1%.
Priority recalls are extension 84.0%, neutral 72.3%, flexion 87.1%; its neutral
score is exact-zero output. The old off-arm fits score 47.5%/45.6% on these same
final files, demonstrating the domain difference. These results belong to the
four-file evaluation fit, not the later six-file deployment refit.

All fits, selection, audit, held-out plots and scores are retained in
`work/emg_detection/results/onarm_v1`. Run `prepare_onarm_install.py` and pass
`results/onarm_firmware_models` to `generate_model_c.py` to reproduce all eleven
model tables. C replay reports for both new types are in
`results/onarm_firmware_validation`. Profile versions 1-18 remain readable.

## Weighted dual blend

**Double EMG Weighted Dual Blend** is detector kind 12 / profile version 19.
Choose two different built-in types from Dual Neural (8), Dual Neural Neutral
Priority (9), On-Arm Dual Neural (10), and On-Arm Neutral Priority (11).
These are detector types, not references to separately saved profiles.

Each component keeps its own head smoothing and onset gate. Both use the blend
profile's flexion/extension thresholds, including optional encoder-dependent
thresholds. The final normalized command is `(weightA * commandA + weightB *
commandB) / (weightA + weightB)`. Opposing commands cancel. The blend's shared
flexion/extension velocity limits and calibrated angle limits apply afterward.
Weights are nonnegative; at least one must be positive. A zero-weight component
is skipped. Defaults are On-Arm Dual Neural and Dual Neural Neutral Priority,
with equal weights. New velocity limits still default to zero.

All four types share the same acquisition filters, feature window and feature
smoothing. Firmware computes those once, then evaluates the two coefficient
sets using shared scratch space and separate small posterior/onset state.
No second FFT or sample buffer is needed. Diagnostic extension/flexion scores
are weighted means; neutral is `1 - abs(blended command)`, not a third network.

Version 19 uses the existing version 13–18 24-byte settings tail, followed by
source A u8, source B u8, weight A u16 and weight B u16, little endian. Weights
are in units of 0.1%, each 0–1000, and are normalized by their sum. Sources must
be distinct IDs 8–11. Versions 1–18 remain readable and unchanged.

The saved catalog now supports 128 profiles. Only occupied slots allocate
profile storage (456 bytes each on ESP32); catalog transfers allocate the
actual serialized size. Unused slots cost one pointer each. Existing BFP1
catalogs remain readable. All 128 occupied slots use about 57 KiB of cache;
save/load also needs temporary space proportional to actual profile lengths.
The active immutable profile read moved from slot 0x80 to 0xFF so saved slot
128 is usable. Upgrade mobile and firmware together.
