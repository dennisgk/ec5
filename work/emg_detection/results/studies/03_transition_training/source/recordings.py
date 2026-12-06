"""Strict reader for EC5's 80-byte-header, 24-byte-record SD files."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import struct
import zlib

import numpy as np

RECORD = np.dtype({
    "names": ["kind", "board", "step", "time_us", "sequence", "raw", "host_us"],
    "formats": ["u1", "u1", "i1", "<u8", "<u4", "<i4", "<u8"],
    "offsets": [0, 1, 2, 4, 12, 16, 12],
    "itemsize": 24,
})


def decode_profile(data: bytes) -> dict:
    cursor = 0

    def take(fmt: str):
        nonlocal cursor
        value = struct.unpack_from("<" + fmt, data, cursor)
        cursor += struct.calcsize("<" + fmt)
        return value[0] if len(value) == 1 else value

    version, length = take("BB")
    name = data[cursor:cursor + length].decode("utf-8")
    cursor += length
    if version != 3:
        raise ValueError("This experiment requires a Double EMG profile")
    boards = []
    for _ in range(2):
        amplifier, pga, hp, lp = take("BBHH")
        notches = [take("HHh") for _ in range(take("B"))]
        ignored = [take("ff") for _ in range(take("B"))]
        minimum, maximum, low_velocity, high_velocity = take("ffhh")
        boards.append(dict(amplifier=amplifier, pga=pga, high_pass_hz=hp / 10,
                           low_pass_hz=lp / 10, notches=notches, ignored=ignored,
                           minimum=minimum, maximum=maximum,
                           velocities=[low_velocity / 10, high_velocity / 10]))
    integration_ms, hop, window, remove_mean, angle, resend, resend_ms, velocity_minimum = take("HHBBfBHh")
    if cursor != len(data):
        raise ValueError("Unexpected profile tail")
    return dict(name=name, boards=boards, integration_ms=integration_ms, hop=hop,
                window=window, remove_mean=bool(remove_mean), maximum_angle=angle,
                resend_ms=resend_ms if resend else 0, velocity_minimum=velocity_minimum / 10)


@dataclass
class Run:
    name: str
    profile: dict
    times: list[np.ndarray]
    values: list[np.ndarray]
    sequences: list[np.ndarray]
    manual_t: np.ndarray
    manual_y: np.ndarray
    audit: dict

    def labels(self, seconds: np.ndarray) -> np.ndarray:
        index = np.searchsorted(self.manual_t, seconds, side="right") - 1
        return self.manual_y[np.maximum(index, 0)]


def load_run(path: Path) -> Run:
    data = path.read_bytes()
    if data[:8] != b"EC5REC01":
        raise ValueError(f"{path}: bad magic")
    version, offset, record_size, profile_size = struct.unpack_from("<4H", data, 8)
    identifier, = struct.unpack_from("<I", data, 16)
    clock, = struct.unpack_from("<I", data, 28)
    start, end = struct.unpack_from("<QQ", data, 32)
    dropped, error, complete, expected_crc = struct.unpack_from("<4I", data, 48)
    if version not in (1, 2) or offset != 80 + profile_size or record_size != 24:
        raise ValueError(f"{path}: unsupported layout")
    if not complete or (len(data) - offset) % record_size:
        raise ValueError(f"{path}: incomplete recording")
    if zlib.crc32(data[80:]) != expected_crc:
        raise ValueError(f"{path}: CRC mismatch")
    profile = decode_profile(data[80:offset])
    records = np.frombuffer(data, RECORD, offset=offset)
    if np.any(records["kind"] > 1) or np.any(records["time_us"] < start):
        raise ValueError(f"{path}: invalid type or timestamp")
    manual = records[records["kind"] == 1]
    order = np.argsort(manual["time_us"], kind="stable")
    manual = manual[order]
    if not len(manual) or np.any(np.abs(manual["step"].astype(int)) > 4):
        raise ValueError(f"{path}: missing/invalid manual events")
    manual_t = (manual["time_us"].astype(np.int64) - int(start)) / 1e6
    manual_y = manual["step"].astype(float) / 4
    audit = dict(file=path.name, id=f"{identifier:08x}", version=version, clock_domain=clock,
                 synchronized=version == 2 and clock == 1, crc_ok=True, sd_discarded=dropped,
                 sd_error=error, duration_s=(end - start) / 1e6,
                 manual_events=len(manual), manual_levels=sorted(np.unique(manual_y).tolist()),
                 profile=profile, boards=[])
    times, values, sequences = [], [], []
    for board in range(2):
        samples = records[(records["kind"] == 0) & (records["board"] == board)]
        t = (samples["time_us"].astype(np.int64) - int(start)) / 1e6
        seq = samples["sequence"].astype(np.uint32)
        dt = np.diff(t)
        delta = np.diff(seq).astype(np.uint32).astype(np.int64)
        if len(t) < 100 or np.any(dt <= 0) or np.any(delta <= 0) or np.any(delta > 2**31):
            raise ValueError(f"{path}: invalid/nonmonotonic samples on board {board}")
        counts = samples["raw"].astype(float)
        mv = counts * 2048 / (8388608 * profile["boards"][board]["pga"])
        times.append(t)
        values.append(mv)
        sequences.append(seq)
        audit["boards"].append(dict(samples=len(t), first_s=t[0], last_s=t[-1],
            median_rate_hz=1 / np.median(dt), effective_rate_hz=(len(t)-1)/(t[-1]-t[0]),
            sequence_missing=int(np.maximum(delta-1, 0).sum()),
            max_gap_s=float(dt.max()), gaps_over_10ms=int(np.sum(dt > .01)),
            adc_clipped_fraction=float(np.mean(np.abs(counts) >= 8388600)),
            mv_percentiles=np.percentile(mv, [.1, 1, 50, 99, 99.9]).tolist()))
    durations = np.diff(np.r_[manual_t, (end-start)/1e6])
    audit["manual_seconds"] = {str(level): float(durations[manual_y == level].sum())
                               for level in sorted(np.unique(manual_y))}
    return Run(path.stem, profile, times, values, sequences, manual_t, manual_y, audit)


if __name__ == "__main__":
    import json
    root = Path(__file__).resolve().parents[2]
    runs = [load_run(p) for p in sorted((root / "runs").glob("*.bin"))]
    print(json.dumps([r.audit for r in runs], indent=2))
