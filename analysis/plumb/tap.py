"""The tap test (parent spec 5.5): is the grip mount rigid?

The firmware's `T` command (firmware/main/tap.c) records ~4 s of raw
accelerometer at 1793.6 Hz nominal with the low-pass filters off and prints
every sample. This module turns that dump into a spectrum of the ringdown after
the strike.

    > 500 Hz  RIGID      -- proceed
    < 200 Hz  COMPLIANT  -- spec 5.5's escalation (but see below)
    between   BETWEEN    -- the spec gives no rule; Will's call

WHAT IT CANNOT TELL YOU
  - Which structure rang. A peak is a resonance of the putter + grip + mount +
    puck system; the shaft and head have modes of their own. A low peak is a
    reason for a control measurement (the same strike with the puck clamped
    hard to the shaft), not by itself a reason for the destructive escalation.
  - Anything above Nyquist (~907 Hz on this unit). A mode above it folds down
    to a false lower frequency unless the part's own decimation removed it;
    the datasheet does not say how well it does.

The frequency axis uses the rate measured from the DRDY edge times in the dump,
not the nominal ODR: this unit runs ~1.1% fast, which would move 600 Hz by 7.
"""

from dataclasses import dataclass, field

import numpy as np
from scipy.signal import find_peaks

FULL_SCALE = (-32768, 32767)
RIGID_ABOVE_HZ = 500.0     # spec 5.5
COMPLIANT_BELOW_HZ = 200.0  # spec 5.5


@dataclass
class Dump:
    header: dict
    counter: np.ndarray   # sensor sample counter, 24-bit, as printed
    edge_us: np.ndarray   # esp_timer at each DRDY edge, 32-bit, as printed
    accel: np.ndarray     # (n, 3) raw counts
    edges: np.ndarray
    late: np.ndarray
    ended: bool           # the "# tap: end" line arrived
    end_n: int | None
    lines_rejected: int = 0


def parse_dump(text: str) -> Dump:
    header: dict = {}
    rows = []
    ended, end_n, rejected = False, None, 0
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("# tap: begin"):
            for tok in line[len("# tap: begin"):].split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    header[k] = v
        elif line.startswith("# tap: end"):
            ended = True
            try:
                end_n = int(line.split("n=")[1].split(";")[0])
            except (IndexError, ValueError):
                end_n = None
        elif line and not line.startswith("#"):
            parts = line.split(",")
            if len(parts) != 7:
                rejected += 1
                continue
            try:
                rows.append([int(p) for p in parts])
            except ValueError:
                rejected += 1
    a = np.array(rows, dtype=np.int64).reshape(-1, 7)
    return Dump(header, a[:, 0], a[:, 1], a[:, 2:5], a[:, 5], a[:, 6],
                ended, end_n, rejected)


def _unwrap(values: np.ndarray, bits: int) -> np.ndarray:
    mod = 1 << bits
    steps = np.diff(values) % mod
    return np.concatenate([[0], np.cumsum(steps)]) + int(values[0]) if len(values) else values


def sample_accounting(d: Dump) -> dict:
    """Loss and duplicates from the sensor's own counter; the rate from the edges."""
    index = _unwrap(d.counter, 24)
    step = np.diff(index)
    new = np.concatenate([[True], step > 0])
    t_us = _unwrap(d.edge_us, 32).astype(float)
    use = new & (d.edges == 1)
    k = index[use].astype(float)
    t = t_us[use]
    slope = np.polyfit(k - k[0], t - t[0], 1)[0] if use.sum() >= 3 else np.nan
    return {
        "produced": int(index[-1] - index[0] + 1) if len(index) else 0,
        "received": int(len(index)),
        "lost": int(np.sum(step[step > 1] - 1)),
        "duplicated": int(np.sum(step == 0)),
        "late": int(np.sum(d.late)),
        "rate_hz": 1e6 / slope if slope and np.isfinite(slope) else float("nan"),
        "index": index,
        "new": new,
    }


@dataclass
class Peak:
    hz: float
    relative_power: float  # to the strongest peak


@dataclass
class TapResult:
    verdict: str
    rate_hz: float
    impact_index: int | None
    window_s: float
    peaks: list[Peak] = field(default_factory=list)
    clipped: int = 0
    lost_in_window: int = 0
    accounting: dict = field(default_factory=dict)
    freqs_hz: np.ndarray | None = None
    power: np.ndarray | None = None


def analyse(d: Dump, window_s: float = 0.5, min_hz: float = 20.0,
            strike_sigmas: float = 20.0, max_peaks: int = 5) -> TapResult:
    """Spectrum of the ringdown after the strike.

    The strike is the first sample whose deviation from the resting signal
    reaches half the largest deviation in the capture. `strike_sigmas` decides
    whether there was a strike at all: the largest deviation against the
    capture's robust noise. It is an instrument choice for "did you hit it",
    not a stroke threshold.
    """
    acc = sample_accounting(d)
    keep = acc["new"]
    index = acc["index"][keep]
    a = d.accel[keep].astype(float)
    rate = acc["rate_hz"]

    dev = np.linalg.norm(a - np.median(a, axis=0), axis=1)
    noise = 1.4826 * np.median(np.abs(dev - np.median(dev))) + 1e-9
    if dev.max() < strike_sigmas * noise:
        return TapResult("NO STRIKE -- nothing stood out of the resting noise",
                         rate, None, 0.0, accounting=acc)

    impact = int(np.argmax(dev >= 0.5 * dev.max()))
    n = int(round(window_s * rate))
    seg_rows = slice(impact, min(impact + n, len(a)))
    seg = a[seg_rows]
    seg_index = index[seg_rows]
    lost_in_window = int(seg_index[-1] - seg_index[0] + 1 - len(seg_index))
    clipped = int(np.sum(np.any((seg <= FULL_SCALE[0]) | (seg >= FULL_SCALE[1]), axis=1)))

    seg = seg - seg.mean(axis=0)
    nfft = 1 << int(np.ceil(np.log2(len(seg) * 8)))
    power = np.sum(np.abs(np.fft.rfft(seg, n=nfft, axis=0)) ** 2, axis=1)
    freqs = np.fft.rfftfreq(nfft, 1.0 / rate)
    band = freqs >= min_hz
    p, f = power[band], freqs[band]
    found, _ = find_peaks(p, prominence=0.05 * p.max())
    found = sorted(found, key=lambda i: p[i], reverse=True)[:max_peaks]
    peaks = [Peak(float(f[i]), float(p[i] / p[found[0]])) for i in found]

    top = peaks[0].hz if peaks else float("nan")
    if not peaks:
        verdict = "NO PEAK found in the ringdown"
    elif top > RIGID_ABOVE_HZ:
        verdict = f"RIGID -- strongest mode {top:.0f} Hz, above {RIGID_ABOVE_HZ:.0f}"
    elif top < COMPLIANT_BELOW_HZ:
        verdict = (f"COMPLIANT -- strongest mode {top:.0f} Hz, below "
                   f"{COMPLIANT_BELOW_HZ:.0f}; run the clamped control before escalating")
    else:
        verdict = (f"BETWEEN -- strongest mode {top:.0f} Hz; spec 5.5 has no rule "
                   f"for {COMPLIANT_BELOW_HZ:.0f}-{RIGID_ABOVE_HZ:.0f} Hz")
    return TapResult(verdict, rate, impact, len(seg) / rate, peaks, clipped,
                     lost_in_window, acc, freqs, power)
