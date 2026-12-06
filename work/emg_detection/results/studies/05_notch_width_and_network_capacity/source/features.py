"""Causal filters and trailing-window features reproducible on a small MCU.

No centered filters, filtfilt, interpolation from future samples, or per-test-run
normalization. Both channels use only samples already acquired by decision time.
"""

from dataclasses import dataclass

import numpy as np
from scipy import signal

from recordings import Run

RATE = 1000
HOP_SECONDS = .020
BANDS = [(20, 45), (75, 110), (130, 180), (200, 300), (300, 440)]


@dataclass
class Frames:
    run: str
    t: np.ndarray
    y: np.ndarray
    stable: np.ndarray
    td: np.ndarray
    spectral: np.ndarray
    rms: np.ndarray
    td_names: list[str]
    spectral_names: list[str]


def filtered(values: np.ndarray, notch: bool = True, high_pass: int = 20, low_pass: int = 450,
             notch_q: float = 30.) -> np.ndarray:
    sos = signal.butter(2, [high_pass, low_pass], btype="bandpass", fs=RATE, output="sos")
    if notch:
        for hz in [60, 120, 180]:
            b, a = signal.iirnotch(hz, notch_q if hz == 60 else 30, fs=RATE)
            sos = np.vstack([sos, signal.tf2sos(b, a)])
    return signal.sosfilt(sos, values)


def extract(run: Run, window: int = 256, notch: bool = True, high_pass: int = 20,
            low_pass: int = 450, notch_q: float = 30.) -> Frames:
    t = np.arange(max(run.times[0][0], run.times[1][0]) + max(.75, window / RATE),
                  min(run.times[0][-1], run.times[1][-1]), HOP_SECONDS)
    channel_td, channel_spectral, rms = [], [], []
    valid = np.ones(len(t), dtype=bool)
    td_names = ["log_rms", "log_mav", "log_waveform_length", "zero_crossings",
                "slope_changes", "crest_factor"]
    for board in range(2):
        indices = np.searchsorted(run.times[board], t, side="right") - 1
        x = filtered(run.values[board], notch, high_pass, low_pass, notch_q)
        windows = np.lib.stride_tricks.sliding_window_view(x, window)[indices-window+1]
        windows = windows - windows.mean(axis=1, keepdims=True)
        energy = np.sqrt(np.mean(windows**2, axis=1) + 1e-12)
        rms.append(energy)
        differences = np.diff(windows, axis=1)
        # Fixed physical threshold rejects tiny zero/slope changes, not learned
        # from the held-out run. All voltages are ADC-input differential mV.
        threshold = .01
        crossings = ((windows[:, :-1] * windows[:, 1:] < 0)
                     & (np.abs(differences) > threshold)).mean(axis=1)
        changes = ((differences[:, :-1] * differences[:, 1:] < 0)
                   & (np.maximum(np.abs(differences[:, :-1]),
                                 np.abs(differences[:, 1:])) > threshold)).mean(axis=1)
        channel_td.append(np.column_stack([
            np.log(energy), np.log(np.mean(np.abs(windows), axis=1) + 1e-6),
            np.log(np.mean(np.abs(differences), axis=1) + 1e-6), crossings, changes,
            np.max(np.abs(windows), axis=1) / np.maximum(energy, 1e-6)]))
        transform = np.fft.rfft(windows * np.hanning(window), axis=1)
        power = np.abs(transform)**2 / (np.sum(np.hanning(window)**2) * RATE)
        frequencies = np.fft.rfftfreq(window, 1 / RATE)
        channel_spectral.append(np.column_stack([
            np.log(np.maximum(np.sum(power[:, (frequencies >= lo) & (frequencies < hi)], axis=1), 1e-12))
            for lo, hi in BANDS]))
        # Reject a trailing window that crossed a missing acquisition sequence
        # or a large timestamp gap. Never fill a gap for feature extraction.
        seq = run.sequences[board]
        sequence_span = (seq[indices] - seq[indices-window+1]).astype(np.uint32)
        valid &= sequence_span == window-1
        valid &= run.times[board][indices] - run.times[board][indices-window+1] < window / RATE * 1.2
        valid &= t - run.times[board][indices] < .01
    td = np.column_stack(channel_td + [channel_td[0][:, 0] - channel_td[1][:, 0]])
    spectral = np.column_stack(channel_spectral + [channel_spectral[0] - channel_spectral[1]])
    transition = np.r_[run.manual_t[0], run.manual_t[1:][np.diff(np.sign(run.manual_y)) != 0]]
    # Use clear direction/rest intervals for supervised fitting. The same mask
    # provides a supplemental steady-direction score, never the primary score.
    # Changes of magnitude within the same direction do NOT remove examples.
    distance = np.min(np.abs(t[:, None] - transition[None, :]), axis=1)
    stable = distance >= .3
    return Frames(run.name, t[valid], run.labels(t)[valid], stable[valid], td[valid], spectral[valid],
                  np.column_stack(rms)[valid],
                  [f"emg{b}_{name}" for b in range(2) for name in td_names] + ["log_rms_ratio"],
                  [f"emg{b}_log_power_{lo}_{hi}" for b in range(2) for lo, hi in BANDS]
                  + [f"log_power_ratio_{lo}_{hi}" for lo, hi in BANDS])
