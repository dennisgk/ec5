# Learned Double EMG profiles

Config in BrachiFlex now offers **Double EMG Learned LDA**, **Double EMG Learned
Neural**, and **Double EMG Learned Trees** alongside the existing Fourier types.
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

The models were trained with amplifier gain 16, ADC PGA gain 1, hardware high-pass
20 Hz and low-pass 450 Hz. These settings are applied to both boards and are
fixed for learned profiles. The firmware rejects direct hardware gain/cutoff
edits while a learned profile is applied. Stop the profile first to change them.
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

All coefficients are constant flash data. One static 11,856-byte workspace is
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
and trees, respectively. Multibyte fields are little-endian, encoded explicitly:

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
updated for versions 4–6. BLE command 19 has an empty payload and returns kind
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
