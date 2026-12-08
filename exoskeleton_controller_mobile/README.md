# BrachiFlex EC5

Rust egui/wgpu BLE application for Windows and iPhone. Config edits SD-backed
EMG profiles, Angle Control sets a position, Auto moves and holds using the
selected profile, and Signals displays onboard telemetry.

## Windows

```powershell
cargo run --release --locked --bin BrachiFlex
```

Use the matching EC5 firmware and updated USB app. Connect USB, click
**Enable Bluetooth control**, then scan in BrachiFlex and select the intended
`BrachiGoon-XXXXXX`. Scanning filters the EC5 service; connection verifies the
service, identity signature and protocol before exposing controls. There is no
automatic connection or automatic motor enable. Identity filtering prevents
accidental device selection; it is not cryptographic authentication.

In Angle Control, stop hold before applying settings. Set the motor turns per
elbow turn and direction. Limits are 0–120°. Calibrate at the position you designate
0°, then Enable hold. Drag in the arm view to point the forearm toward the
mouse/finger's intersection with its rotation plane. The view is rotated so the
lower brace points down at 0°. The model and cyan needle follow reported encoder
feedback; the yellow handle shows the requested angle. Raycast markers identify
the surface under the pointer and the grabbed point on the moving model.
Calibration/enable
may briefly enable the motor at zero speed to obtain fresh encoder feedback.
The firmware computes position control at 100 Hz; touch/mouse targets are
coalesced at up to 20 Hz.

In Config, save a named Single or Double EMG profile to the ESP32's SD card.
Learned Double EMG LDA, Neural, and Trees types are also available. They use both
boards with fixed trained preprocessing and signed flexion/extension velocity
limits, with neutral detected onboard. See
[learned profiles](../exoskeleton_controller/LEARNED_PROFILES.md) for settings,
timing diagnostics, compatibility, and validation details.
**Double EMG Neural 0001** is the separately trained 0001-only, 8-neuron model.
It applies amplifier 16× / PGA 1× and hardware cutoffs 70.9/152 Hz on both boards.
Create a profile of that type, set signed velocity limits, Save, and select it in
Auto. Learned velocity limits default to zero, so setting them is required for
nonzero movement output. Existing profile types remain available.
**Double EMG Trees Other** is the newer direction-only model trained on the
eleven `runs/other` recordings. It applies amplifier 4x / PGA 4x and 20-450 Hz
hardware filtering. Set its positive flexion and negative extension velocities,
Save, then select the profile on Auto. Neutral produces zero velocity; detected
motion follows an S-curve from each direction's configured confidence threshold
to full velocity at 100%. Separate flexion/extension thresholds default to 50%.
At those defaults 75% confidence means half speed. Save and reapply the profile
after changing thresholds. New saved profiles require firmware supporting
profile version 13; existing version 9/11 profiles remain readable.
**Double EMG Neural Other** adds the small 16-neuron network trained on those
same eleven recordings. It uses the same hardware settings and confidence-based
speed scaling as Trees Other, with separate flexion and extension velocity
limits and independent thresholds. New saved profiles use version 14; existing
version 10/12 profiles remain readable.
Both Other types also offer **Use encoder angle for confidence thresholds**.
Set each direction's threshold at 0 degrees and at the profile's Maximum angle;
the ESP32 interpolates linearly from the calibrated measured encoder angle,
then applies its existing sigmoid speed curve. Suggested defaults are flexion
40% -> 70% and extension 70% -> 40%. Enable the option, Save and reapply the
profile. Calibration and fresh motor feedback are required for angle mode.
Auto also graphs Extension, Neutral and Flexion confidences for Trees and Neural
profiles. Streaming starts with Auto and can be paused using **Stream confidences**.
The plot includes Autoscroll X and X window controls, with a fixed 0-100% Y axis.
Values come from the ESP32's smoothed classifier outputs before thresholding;
the app does not calculate them or relay motor decisions. After reconnecting
to an already-running Auto mode, enable the stream checkbox to resume the graph.
The profile list also includes **Double EMG Dual Neural** and **Double EMG Dual
Neural Neutral Priority**. Both use two separate 16-neuron movement networks;
Neutral Priority adds the tested three-frame onset requirement and rejects
commands below 5% of the configured direction velocity. Their default thresholds
are extension 25% and flexion 40%; both use hardware gains 4x/4x and 20-450 Hz.
Set velocity limits, Save, and select the profile in Auto. The confidence graph
labels neutral as derived; the three plotted scores do not need to sum to 100%.
These types require firmware supporting profile versions 15/16.
The separate **Double EMG On-Arm Dual Neural** and **Double EMG On-Arm Neutral
Priority** types are trained on `runs/onarm`, using two 24-neuron networks.
They retain gains 4x/4x, 20-450 Hz hardware filtering, extension 25% / flexion 40%
defaults, and existing graph/angle controls. Their profile versions are 17/18.

**Double EMG Weighted Dual Blend** combines two distinct dual-network detector
types with adjustable weights. Select A/B and their weights in the profile
editor, then set the shared velocity limits and confidence thresholds. Each
type keeps its onset policy; final signed outputs are averaged by weight before
velocity limits apply. The catalog now supports 128 saved profiles. Update both
firmware and mobile for profile version 19 and the new active-profile read ID.

Auto includes **Pineapple Mode**, enabled by default on the controller. It can
be toggled while Auto is running. With dual-network profiles (including the
weighted blend), neutral detection accepts externally moved encoder positions
instead of returning to the previous angle. Turning it off resumes position
holding. Configured angle limits still apply; Angle Control is unchanged.

The previous off-arm types and saved profiles remain available. Select the new
type in Config, set velocities, Save, then select it in Auto after calibration.
Double EMG uses both inputs with opposite velocity signs and shares its
Advanced Settings. **Absolute Velocity Minimum** blocks small net velocities
after the two signed velocities are added. In Auto,
choose a saved profile, calibrate, then enable. An out-of-range start returns
to the nearest bound before accepting EMG movement. Use Stop before switching
motor modes. Saving edits to a running profile takes effect the next time it
is enabled.

In Signals, choose a profile to preview with the motor stopped, or use the
locked running profile in Auto. Angle Control disables Signals. Select the
plots and enable streaming. The ESP32 computes all signal and motor results.
Double EMG plots both boards in different colors. Detection also shows their
combined velocity after the deadband.
Plot telemetry may be decimated or skipped when the BLE link is busy.

## Record

Select **Double EMG Raw Profile**, a saved Double EMG profile, and **Manual Box
1-9**, then Start. Auto, Angle Control and Signals streaming must be stopped.
Recording inhibits motor output and locks the other activity pages until Stop.
Only hardware gains/cutoffs and the profile's resend setting are used: software
notches, integration, FFT and detection are disabled for this raw acquisition.

The manual value starts at zero. Type a digit into the focused textbox: 1–9 map
to -1, -0.75, -0.5, -0.25, 0, 0.25, 0.5, 0.75, 1. Each keystroke updates the value
and clears the textbox. Negative means extension; positive means contraction.
The graph shows both raw EMGs in mV and the manual value, with independent
Autoscroll X / Autoscroll Y switches and an X window in seconds.

Full-rate EMG and manual-input events are written continuously to
`/sdcard/records/0001_<id>.bin`, then `0002_<id>.bin`, and so on. Prefixes are
decimal, at least four digits, and expand beyond 9999. The firmware durably
reserves the next number in ESP32 NVS before starting and also checks the largest
existing SD prefix. Restarting or deleting a recording does not reuse its number;
failed starts can leave gaps. Erasing NVS and deleting the SD history removes
that ordering history. Exhaustion at uint32 maximum fails rather than wrapping.
Existing `<id>.bin` files remain downloadable and are not renamed retrospectively.
The live graph uses the reduced Signals preview;
preview gaps do not imply gaps in the saved recording. Manual events receive
ESP32 timestamps on arrival and retain the host input elapsed time as well.
BLE input latency remains, but both recorded event types use the **same LP
acquisition clock**, including the recording start/end. Time zero is established
after SD setup finishes, with an initial manual value of zero. The plot follows
received EMG timestamps and holds future manual events until the EMG preview
catches up; it never extends the manual trace using a phone/PC stopwatch.
Version-2 recording files identify this clock domain. Older version-1 files can
still be exported, but their metadata warns that mixed-clock alignment cannot
be verified or retroactively repaired.

A low-priority HP task batches SD writes through a bounded 2,048-event queue
(48 KiB, approximately one second at two 1 kHz inputs). LP acquisition never
waits for storage. Storage stalls, queue overflow and SD errors are reported;
they cannot be guaranteed away. The file is flushed/synced about once a second
and finalized on Stop or BLE disconnect. Sudden power loss may leave an
incomplete file. No recording auto-resumes after reboot.

After Stop, **Save data** downloads the entire SD recording with offset-based
recovery and CRC32 verification, then exports `samples.csv`, `recording.bin`,
`profile.bin`, readable profile settings and timestamp/unit notes. CSV preserves
device microsecond timestamps, signed ADC counts, mV, per-board sequences,
manual events and sequence gaps; rows retain acquisition/queue order.
The default local folder is Documents/BrachiFlex Recordings. On iPhone use
Files → On My iPhone → BrachiFlex. Downloading does not delete the SD file.
Use **Load latest SD recording** to retrieve the last file after reconnecting
or restarting the app/device. Older files remain available on the SD card.
An incomplete or corrupt file is retained locally as `recording.part` with
an explicit export error; it is never silently presented as complete data.

Controls use 18-point text and at least 48-point interaction heights on Windows
and iPhone. Angle settings include Fast/Gentle presets and custom gain, speed,
acceleration and deadband. Stop hold before applying a preset. Fast defaults are
gain 40/s, speed limit 720°/s, acceleration 7200°/s², deadband 0.5°. Actual motion
depends on motor response, transmission ratio and the motor's ±50 rad/s limit;
the firmware reduces requested speed near the target to brake.
Existing SD profiles keep their saved response values. To update one, select
Fast, Apply angle settings, then save autoconfig from the updated USB app.

Angle Control and Auto continue onboard after disconnection. USB remains
available for settings and for **Disable Bluetooth control**, which stops motion
and returns ownership to USB. Stop also remains available from either app.
CAN faults and stale motor feedback still inhibit output. After a reboot,
Angle Control must be recalibrated and enabled again.

The shared arm model omits the straps, battery and battery connector. The original and edited
Blender working copies and exporter live in the parent EC5 `work/` directory;
they are not required to build this repository. The fixed and moving assemblies
and elbow pivot are retained as named nodes. Rendering uses DirectX 12 on
Windows and Metal on Apple platforms.

## iPhone / IPA on a Mac

Install Xcode, select its command-line tools, install Rust and XcodeGen
(`brew install xcodegen`), then clone/sync this repository.

```bash
# Compile and link without signing (also used in CI):
bash scripts/build-ios.sh --unsigned

# Archive with automatically detected Apple team and Xcode-managed signing:
bash scripts/build-ios.sh

# Export a development/debugging IPA with automatically detected team:
bash scripts/export-ipa.sh
```

The scripts select the installed full Xcode if DEVELOPER_DIR is unset, including
when xcode-select still points at Command Line Tools. Team detection reads local
Xcode provisioning-team metadata, valid signing certificates (the subject OU,
not the CN suffix), and provisioning profiles. It never exports private keys or
reads Apple ID credentials. Multiple ambiguous teams require an explicit
`export APPLE_TEAM_ID=YOUR_ACTUAL_TEAM_ID`. You can pass your own ExportOptions
plist to export-ipa.sh or set APPLE_EXPORT_METHOD for another distribution method.

The output IPA is in `ios/build/ipa/`. Alternatively export the archive from
Xcode Organizer. A target triple alone cannot create an installable, signed IPA;
Apple signing/provisioning and a Mac are required. The included example uses
development/debugging export; distribution methods depend on your account.
Set a different bundle identifier in `ios/project.yml` if your team needs it.

The small Objective-C executable enters Rust on the main thread. winit owns
UIApplication and egui owns the UI; there is no WebView. The Info.plist includes
Bluetooth usage descriptions. BLE permission refusal is reported in Connect.
No background Bluetooth entitlement is requested: the controller holds locally
while iOS suspends the app, and reconnection reads current state.

Windows builds/tests do not establish that an iOS SDK, signing setup, physical
iPhone BLE connection, or real motor works. Run the unsigned Mac CI job and then
test a signed application on the intended iPhone/Xcode combination.

## Checks

```powershell
cargo fmt --check
cargo clippy --locked --all-targets -- -D warnings
cargo test --locked
cargo build --release --locked
# Optional offscreen renderer check; no Bluetooth access:
cargo test --locked --lib render_arm_without_ble -- --ignored
```

No check scans for or connects to a physical BLE device. The GitHub workflow also
builds and links an unsigned iOS application on macOS. Hardware acceptance should
cover wrong-device rejection, permission denial, repeated connect/disconnect,
USB takeover while dragging, continued local hold without the phone, CAN feedback
loss, and calibration with the actual transmission ratio and direction.

The included [BLE protocol](docs/BLE_PROTOCOL.md) defines all GATT UUIDs and byte
layouts. It is copied from the matching firmware's canonical `BLE_PROTOCOL.md`.
