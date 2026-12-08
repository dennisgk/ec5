# EC5 BLE, ownership, and autoconfig

## Control lifetime

Motor output is local: stopped/manual velocity, USB EMG control, Angle Control,
or mobile profile Auto.
Transport sessions do not own its lifetime. USB HELLO/disconnect/watchdog expiry
and BLE disconnect preserve active motor modes, their DSP settings, and targets.
BLE disconnect clears mobile streaming and ends stopped-mode preview.
Explicit Stop, ownership handoff, Delete autoconfig, CAN faults and stale motor
feedback still stop/inhibit output. Reconnection never replays a motion command.

USB retains diagnostics, SD save/delete and BLE enable/disable. During mobile Auto
or an active preview, USB EMG-setting writes return status 13.
While Bluetooth owns motion, nonzero USB velocity and EMG arming are rejected
with status 13. Either transport can explicitly stop. USB Disable Bluetooth
stops motion, terminates the BLE link and restores USB motor access. BLE enable
also stops earlier manual/EMG motion. A connection alone never enables hold.

## GATT v1

Service UUID: `7c38a100-e82d-4ec1-a271-f2186a40c005`.
Characteristic UUIDs share the suffix and differ in the first word:

| UUID first word | Characteristic | Access | Bytes |
|---|---|---|---|
| 7c38a101 | Identity | Read | 8 |
| 7c38a102 | Command | Write with response | 4–20 |
| 7c38a103 | Result | Notify | 5–20 |
| 7c38a104 | State | Read / Notify | 20 |
| 7c38a105 | Mechanics | Read | 16 |
| 7c38a106 | Dynamics | Read | 16 |
| 7c38a107 | Mobile mode | Read / Notify | 20 |
| 7c38a108 | Signal batches | Notify | 11 to negotiated ATT payload limit |

All multibyte values are little endian. Floats are finite IEEE754 f32. No native
struct padding, ASCII framing, Base64, or JSON is used in BLE messages. Commands,
results, and snapshots fit the minimum 23-byte ATT MTU. Signal notifications use
the negotiated limit. BLE has one permitted connection.

Identity: `[version=1 u8, factory MAC u8[6], signature=0xC5 u8]`.
Advertised name: `BrachiGoon-` plus the final three MAC bytes as hex. Filter on
the service UUID, require explicit device selection, discover the expected
service/characteristics and verify identity before issuing commands. This is
accidental-device filtering, not authenticated pairing or encryption.

Command: `[version=1 u8, operation u8, request_id u16, payload...]`.
Result: `[version=1 u8, operation u8, request_id u16, status u8, success_body...]`.
One application command is outstanding per client. IDs increase; reconnect
before u16 exhaustion. GATT Write completion is receipt, not command success;
wait for the matching Result. Do not blindly replay motion after a timeout.
The worker caches its last result and rejects ID reuse with different bytes.

| Operation | Payload | Effect |
|---|---|---|
| 1 | empty | Stop; obtain fresh zero-speed feedback; calibrate current encoder as 0° |
| 2 | minimum f32=0, maximum f32=120 | Confirm mobile Angle Control limits while stopped |
| 3 | motor/elbow ratio f32, direction i8 (+1/-1) | Set mechanics, invalidates calibration if changed |
| 4 | gain f32, speed f32, acceleration f32, deadband f32 | Set dynamics, hold must be off |
| 5 | target elbow degrees f32 | Clamp target to limits; requires enabled hold |
| 6 | enabled u8 (0/1) | Enable at measured position, or stop |
| 7 | empty | Stop from either ownership mode |
| 8 | empty | Returns catalog count u8 |
| 9 | slot u8, offset u16 | Returns total length u16 and up to 13 bytes from offset |
| 10 | slot u8, expected revision u32, length u16 | Begin a profile save. Slot 0/revision 0 creates |
| 11 | offset u16, 1–14 bytes | Append bytes at the next required offset |
| 12 | empty | Commit staged profile. Returns slot u8 and revision u32 |
| 13 | slot u8, revision u32 | Enable Auto using the matching revision while stopped |
| 14 | slot u8, revision u32, mask u8 | Apply Signals subscription. Returns epoch u16 |
| 15 | slot u8, revision u32, enabled u8, host Unix us u64 | Start/stop SD raw Double EMG recording; start returns epoch u16, device start us u64, recording ID u32 |
| 16 | recording ID u32, manual step i8 (-4..4), host elapsed us u64 | Append manual event to SD; returns device timestamp u64 |
| 17 | recording ID u32 (0 = latest) | Closed-file information: ID u32, bytes u32, error u8, finalized u8, discarded u32 |
| 18 | recording ID u32, offset u32, credits u8 (0..32) | Read up to credits file notifications starting at offset; zero closes the reader |
| 19 | empty | Return detector kind/ready u8, then frames/maximum DSP time/resets u32 |
| 20 | enabled u8 (0/1) | Set Pineapple Mode immediately, including during Auto |

Recording requires a Double EMG profile, no active angle/Auto controller and no
existing Signals subscription. It inhibits motor output before applying hardware
settings. Software notch, integration, FFT and detection are disabled; acquisition
continues on LP. Profile activation, calibration and Signals subscription are
rejected during recording. Operation 15 with enabled=0 ends acquisition without
selecting a motor mode. Stop/disconnect drains and finalizes the SD file.

Mobile mode flags add bit 2 for recording (mode stays Stopped), bit 3 for fatal
SD error and bit 4 for discarded recording events. Live raw preview retains
Signals' rate reduction and fragment schema. Full-rate samples stay on SD.
The acquisition path only enqueues fixed 24-byte records, without blocking or
per-sample allocation. A priority-3 HP task writes batches through a 2,048-event
queue, syncs periodically and finalizes on Stop. No filesystem calls run on LP.

Download notifications on Stream are `[version=2 u8, kind=16 u8, recording ID u32,
offset u32, data...]`, fitting ATT MTU-3 (up to 244 bytes). They are only sent
after explicit credits and only with recording stopped. The laptop advances
only contiguous offsets, re-requests missing bytes, and validates the file CRC.
Credits bound server work; disconnect closes the reader. No SD file is deleted
after download. `/records/latest.id` identifies the most recently started file.

SD binary format, little-endian: 80-byte header, profile bytes, then fixed
24-byte items. Header offsets: 0 magic `EC5REC01`; 8 version u16=2; 10 data offset
u16; 12 item size u16=24; 14 profile size u16; 16 ID u32; 20 profile slot u8;
24 profile revision u32; 28 clock domain u32=1 (LP acquisition); 32 start us u64;
40 end us u64; 48 discarded u32;
52 error u32 (0=none, 1=queue full, 2=write/size limit, 3=sync/close);
56 finalized u32; 60 CRC32 u32 of profile+items; 64 host Start-command Unix us u64;
72 independent HP esp_timer start reference u64 (diagnostic only).
Other bytes are reserved zero. Item offsets: 0 kind u8 (0=EMG, 1=manual);
1 board u8; 2 manual step i8; 4 device time us u64; EMG has sequence u32 at 12
and signed raw ADC i32 at 16; manual has host input elapsed us u64 at 12.
Other item bytes are reserved zero. No software filtering/display decimation
is applied to SD samples. Manual value is step/4; arrival timestamp uses the
acquisition clock, with BLE input latency still present.
Start time is established only after slow SD preparation finishes, together
with the queued initial manual=0 event. Manual/start/end timestamps sample the
same LP counter mapping as EMG, never the independent HP timer. The preview X
axis follows received EMG device time and clips manual trace continuation at
that watermark; host stopwatch progress does not extend or shift any trace.
Legacy file version 1 is readable with an explicit mixed-clock warning, not a
claim of verified alignment. Its unknown clock offset cannot be reconstructed.

State: `[version u8, bluetooth_owner u8, flags u8, motor_fault u8,
measured_degrees f32, target_degrees f32, motor_velocity_rad_s f32, sequence u32]`.
Flags: bit 0 Angle Control enabled, bit 1 calibrated. Auto is reported in the
separate Mobile mode snapshot. The current state remains readable.

Mechanics: `[ratio f32, direction f32, minimum f32, maximum f32]`.
Dynamics: `[gain f32, speed f32, acceleration f32, deadband f32]`.

Status codes reuse GOON: 0 success, 1 invalid, 6 not ready, 7 motor fault,
12 canceled, 13 competing motor owner, 14 SD failure. Advertising begins only
when Bluetooth control is enabled, including a saved startup setting.

## Mobile profiles and Signals

Profile reads contain a revision u32 followed by the profile. Slots are 1-based.
Slot `0xFF` reads the immutable revision currently running in Auto. Slots 1–128
are saved profiles; 128 is a regular saved slot, not an active-profile alias.
Update firmware and mobile together for this change. A profile
starts with version u8 (1–3) and name length u8 followed by 1–32 UTF-8 bytes.

1. EMG board u8 (0 or 1), amplifier u8, PGA u8, high-pass u16 and low-pass u16 in tenths of Hz.
2. Notch count u8, then frequency u16, width u16, center i16 for each notch, in tenths of Hz and dB.
3. Ignored segment count u8, then low and high f32 Hz for each segment. Bin masking includes both endpoints.
4. Minimum and maximum peak f32, then their associated velocities i16 in tenths of rad/s.
5. Integration window u16 ms, FFT hop u16 samples, window u8 (0 rectangular, 1 Hann), remove-mean u8, and maximum angle f32 degrees.
6. Version 2 adds resend enabled u8 (0 or 1) and resend interval u16 ms (100–65535). Version 1 loads with resend off and an editor default of 1000 ms.

Version 3 is Double EMG. After the name it stores two input records (items 1–4
without the board byte), in EMG 0 then EMG 1 order. Items 5–6 are shared and
follow both input records. A final u16 holds Absolute Velocity Minimum in
tenths of rad/s (0–500). Each input's endpoints must both be strictly positive
or both strictly negative, and the inputs must have opposite signs. The maximum
profile length is 448 bytes. Versions 1–2 remain Single EMG.

`/sdcard/profiles.dat` begins with `BFP1` and count u8, followed by each slot in
order. Each slot contains revision u32, length u16, and profile bytes. A final
CRC32/ISO-HDLC u32 covers all prior bytes. The catalog has 128 slots and uses
verified temp/backup replacement. Saving a profile updates storage. Auto keeps
the revision it armed. Reboot requires calibration and explicit enable.

Mobile mode is `[version u8, mode u8, slot u8, flags u8, revision u32,
epoch u16, mask u8, board u8, applied_high_pass f32, applied_low_pass f32]`.
Modes are Stopped=0, Angle=1, Auto=2. Flag bit 0 is boundary recovery and bit 1
is waiting for fresh FFT. Stopped preview uses mode 0 with its slot
and stream mask. Angle rejects streaming. Auto accepts only its running profile.
Stopped mode can preview any saved profile with motor output inhibited.
A zero mask disables streaming.
Flag bit 5 reports Pineapple Mode, enabled by default at boot/reset. Operation
20 can toggle it without stopping, reapplying a profile, or restarting DSP.
During Auto with dual-network types 8–12, a fresh zero normalized detector
command lets the target follow the current encoder and requests zero velocity
inside the allowed angle range. This uses the detector command before velocity
caps, not a zero caused by a disabled velocity direction. Disabling the option
resumes holding the last accepted position. Angle Control, other detector types,
startup boundary recovery and stale-data handling are unchanged. Excursions
outside the angle bounds still correct toward the nearest bound. The option
survives transport disconnects; it is runtime state rather than an SD profile
field. Firmware and mobile must both support flag bit 5 and operation 20.
The board byte is 0 or 1 for a single input and 2 for Double EMG. For Double
EMG the cutoff fields describe EMG 0.

Stream mask bits and batch kinds use this order: raw, filtered, integration,
Fourier, detection, encoder. Notifications start with `[version u8, kind u8,
epoch u16, batch_id u16, offset u16, total u16]`, followed by bytes at the
specified offset. Assemble one batch at a time, up to 533 bytes, and discard
incomplete batches or other epochs. Firmware replaces stale graph samples and
discards failed telemetry notifications.

For Double EMG, the kind byte uses bit 3 to mark EMG 1 on kinds 0–4.
Kind 6 carries the firmware's combined velocity after deadband, using the
ordinary time-series value format and the detection subscription bit. Encoder
and combined velocity each have one source. Single EMG retains the original
kind byte.

Fourier batches are a 17-byte exclusion mask followed by 129 f32 PSD bins
at 1000 Hz / 256 samples. Other batches start with count u8 and base time u32 ms,
then points with offset u16 ms and value f32. Values are raw/filtered mV,
weighted integral mV·s, detection peak mV²/Hz, or encoder radians. Detection
points also contain mapped velocity f32 rad/s and detected flag u8. Preview
shows the hypothetical velocity. Encoder samples require fresh CAN feedback.

### Auto confidence stream

Subscription bit 6 (`0x40`) enables learned class confidences. A successful Auto
start for a Trees or Neural profile enables this bit by default. The Auto page
can pause/resume it without disabling Auto. Signals subscriptions preserve this
bit while Auto is active. Stop, profile changes and BLE disconnect clear the
subscription; reconnecting to persistent Auto can resume it using the checkbox.

Kind 7 has one source, without an EMG board bit. The existing fragmentation and
epoch header remains unchanged. Its little-endian payload is count u8 (1-16),
base device time u32 milliseconds, then count records of offset u16 milliseconds
and three float32 values in **extension, neutral, flexion** order. Payload size
must be exactly `5 + 14 * count`. These are the ESP32's smoothed classifier
outputs before confidence gating, encoder-dependent thresholds and speed mapping.
They are model scores, not calibrated probabilities of physical intent.

A dedicated fixed 16-record ring retains recent values and overwrites the
oldest under congestion. Updates are limited to 25 Hz, or 10 Hz at minimum ATT
MTU. Only the BLE task serializes/fragments/sends. The acquisition/DSP path copies
three floats into the bounded queue and performs no allocation or network calls.
Rust validates lengths/finite ranges, plots all classes on 0-100% axes, breaks
lines across gaps and bounds its history. This does not change motor decisions.

Learned profile formats through versions 17/18, including confidence thresholds
and angle-dependent endpoints, are documented in `LEARNED_PROFILES.md`.
Dual Neural profiles (15/16) send independent extension/flexion scores. Their
neutral field is `1 - abs(gated_command)` after onset confirmation. The three
fields are bounded individually by 0..1 but need not sum to one. Earlier models
retain their smoothed three-class outputs. The wire payload and epoch handling
are unchanged. The mobile UI labels this third line "Neutral (derived)".
On-arm models use versions 17/18 with the same layout and confidence semantics;
they append model IDs 10/11 and preserve all earlier profiles and model IDs.

## Angle loop

The motor task computes position feedback at 100 Hz. BLE Stop also latches a
request for the motor task so it can inhibit output independently of a busy BLE
worker. Ratio is **motor rotations per elbow rotation**. Elbow degrees =
`(unwrapped_encoder - zero) * 180/pi * direction / ratio`. RobStride feedback
wraps over [-4pi,+4pi]; continuous hold unwraps consecutive feedback positions.
Startup or changed mechanics invalidate calibration.

The outer position loop uses measured motor velocity, converted to elbow degrees/s,
to preview 150 ms of motion before braking. Its requested elbow velocity is
`gain / (1 + gain * 0.15) * (position_error - measured_elbow_velocity * 0.15)`.
This bounds the effective outer-loop gain even with existing aggressive profiles.
Speed and stopping-distance limits still apply; motor velocity remains capped at
±50 rad/s. Acceleration limits increases in command magnitude. Braking commands
decrease immediately, and reversals pass through zero before accelerating again.
These are command limits, not a measurement of the arm's physical braking ability.
Encoder tracking also updates while hold is off
whenever fresh feedback is available.
Outward motion at an elbow limit is suppressed. Stale/non-finite feedback
requests zero; the existing CAN task's feedback timeout still faults/inhibits.
Both mobile modes first recover inward if started outside their limits. Angle
Control uses 0–120°. Auto uses 0° through the profile maximum. Fresh FFT results
advance the Auto target using the velocity curve. Below threshold, Auto holds
the target. Stale FFT data freezes advancement and holds the last measured
position while encoder feedback remains healthy.
For Double EMG each board supplies its own velocity from its own fresh FFT.
The firmware adds the velocities and holds the target when the absolute sum
is at or below Absolute Velocity Minimum. Both decisions must be fresh, and
both must be newer than boundary recovery to advance the target afterward.
Defaults: ratio 1, direction +1, limits 0–120°, gain 40/s, speed 720°/s,
acceleration 7200°/s², deadband 0.5°. Configurable speed is up to 720°/s and
acceleration up to 10000°/s². Existing SD configurations retain their saved
values. Do not assume these establish physical limits or guarantee settling time.

## USB extension operations

GOON framing remains unchanged. Argument validation precedes side effects.

| Operation | Arguments | Successful result body |
|---|---|---|
| 28 Begin autoconfig | JSON length u16, 1–32768 | empty |
| 29 Write autoconfig | next offset u16, 1–158 data bytes | empty |
| 30 Commit autoconfig | empty | empty |
| 31 Delete autoconfig | empty | empty |
| 32 Bluetooth | enabled u8 (0/1) | empty |
| 33 Control state | empty | fixed 76 bytes below |
| 34 Angle configuration | mechanics then dynamics, eight f32 | empty |

Uploads are sequential and volatile until Commit. Transport retirement cancels
an unfinished upload. Explicit Save never changes live device settings.
Desktop chunks currently contain 150 JSON bytes each. Command replay protection
applies to every chunk and Commit.

Control state: Bluetooth u8, hold enabled u8, calibrated u8, mode u8
(0 stopped/1 manual/2 EMG/3 angle); manual velocity f32; eight angle config f32;
eight BLE diagnostic u32; last SD/config error u32.
BLE diagnostics: available, host synced, last error, queue-full count,
notification failure count, free internal heap, minimum internal heap, worker
stack high-water bytes. SD errors may be ESP error codes, errno, or validation
status; an absent SD card does not disable USB or BLE.

## SD persistence

SDSPI: MOSI20, MISO21, SCK19, CS18, initially 10 MHz. The firmware never formats
the card. `/sdcard/autoconfig.json` is an EC5 JSON profile, at most 32 KiB.
Version 2 adds `motor: { bluetooth, manual_velocity, angle: { ratio, direction,
minimum, maximum, gain, speed, acceleration, deadband } }` to the existing
`project`, `schema_version`, `device`, and `display` fields. Version 1 imports
with Bluetooth off, zero manual velocity, and default angle parameters.

The desktop obtains confirmed device/motor settings, then uploads the JSON.
Editor drafts are excluded. JSON is parsed only during Save validation/startup;
BLE callbacks, acquisition and control never parse JSON.

Commit validates the complete profile, writes `.tmp`, flushes/syncs/closes,
verifies the bytes, moves the prior file to `.bak`, then promotes the temp file.
Startup tries the primary and then a validated backup. This is bounded recovery,
not a guarantee against arbitrary FAT/card failure or removal during a write.

Startup restores hardware/DSP settings and saved BLE on/off. Saved manual
velocity or EMG ownership may activate once motor/configuration prerequisites
are ready, without a USB connection. A Bluetooth-enabled profile starts stopped
and advertising; angle hold needs calibration and enable after reboot. No SD
writes happen automatically on settings changes or while dragging.

Delete first stops and resets runtime settings, then removes primary, backup
and temp files. A deletion failure is reported: the old file might otherwise
restore settings on the next boot. No SD card is needed for ordinary operation.

## Failure containment and acceptance

NimBLE has one connection and fixed pools. Application requests use an eight-job
queue of at most 20 bytes each. Callbacks only copy/validate or read cached
snapshots. The low-priority worker handles commands; notifications use NimBLE
mbufs and release them through its send API. Errors are counted, not retried in
a tight loop. The host runs below acquisition priorities.

Essential USB queues/driver and static USB task stacks are reserved before
optional BLE. BLE checks internal heap/headroom and task creation failures;
failed initialization reports diagnostics rather than calling ESP_ERROR_CHECK.
No application can guarantee a bug-free third-party stack. Before relying on
hardware operation, test repeated connections, malformed/overloaded writes,
low heap, USB takeover, SD removal, continued local mode after disconnect,
calibration direction/ratio, limit behavior, CAN faults and LP timing counters.
Do not interpret successful builds/host tests as those hardware checks passing.
