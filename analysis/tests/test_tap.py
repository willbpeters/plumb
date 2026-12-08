"""plumb/tap.py against ground truth: synthetic ringdowns at known frequencies.

The dumps are built by hand here, in the firmware's printed format
(firmware/main/tap.c), not with anything plumb.tap exports, so a parser bug
cannot hide behind a shared encoder.
"""

import numpy as np
import pytest

from plumb.tap import analyse, parse_dump, sample_accounting

RATE_HZ = 1813.9          # this unit runs ~1.1% fast of 1793.6 nominal
COUNTS_PER_G = 32768 / 16


def make_dump(accel_g, rate_hz=RATE_HZ, t0_counter=100, edge0_us=5_000_000,
              drop=(), duplicate=(), late=(), jitter_us=3.0, seed=0, header=None):
    """accel_g: (n, 3) in g. Returns the text the firmware would print."""
    rng = np.random.default_rng(seed)
    counts = np.clip(np.round(np.asarray(accel_g) * COUNTS_PER_G), -32768, 32767)
    lines = [header or "# tap: begin n=? read_errors=0 drdy_timeouts=0 read_us_max=410 "
             "mode=ESP_OK odr_nominal_hz=1793.6 accel_fs_g=16 lpf=off",
             "# tap: columns timestamp,edge_us,ax,ay,az,edges,late"]
    k = 0
    for i in range(len(counts)):
        if i in drop:
            continue
        reps = 2 if i in duplicate else 1
        for _ in range(reps):
            ts = (t0_counter + i) & 0xFFFFFF
            edge = int(edge0_us + i * 1e6 / rate_hz + rng.normal(0, jitter_us)) & 0xFFFFFFFF
            ax, ay, az = (int(v) for v in counts[i])
            edges = 2 if (i - 1) in drop else 1
            lines.append(f"{ts},{edge},{ax},{ay},{az},{edges},{1 if i in late else 0}")
            k += 1
    lines.append(f"# tap: end n={k}; rebooting to the stroke configuration")
    return "\n".join(lines) + "\n"


def ringdown(freqs_hz, amps_g, zetas, n=7200, impact_at=2000, rate_hz=RATE_HZ,
             noise_g=0.004, seed=1):
    """Resting gravity on z, a strike at `impact_at`, then damped modes."""
    rng = np.random.default_rng(seed)
    t = (np.arange(n) - impact_at) / rate_hz
    a = np.zeros((n, 3))
    a[:, 2] = 1.0
    after = t >= 0
    for f, amp, z in zip(freqs_hz, amps_g, zetas):
        w = 2 * np.pi * f
        mode = amp * np.exp(-z * w * t[after]) * np.sin(w * np.sqrt(1 - z * z) * t[after])
        a[after, 0] += mode
        a[after, 1] += 0.5 * mode
    a += rng.normal(0, noise_g, a.shape)
    return a


def test_parses_header_columns_and_rows():
    d = parse_dump(make_dump(ringdown([600], [2.0], [0.02], n=50, impact_at=10)))
    assert d.header["mode"] == "ESP_OK"
    assert d.header["odr_nominal_hz"] == "1793.6"
    assert d.counter.shape == (50,) and d.accel.shape == (50, 3)
    assert d.ended and d.end_n == 50


def test_missing_end_line_is_reported_not_hidden():
    text = make_dump(ringdown([600], [2.0], [0.02], n=50, impact_at=10))
    truncated = text[: text.index("# tap: end")]
    assert not parse_dump(truncated).ended


def test_accounting_counts_loss_duplicates_late_across_counter_wrap():
    accel = ringdown([600], [1.0], [0.02], n=400, impact_at=100)
    text = make_dump(accel, t0_counter=0xFFFFFF - 150, drop={50, 51, 300},
                     duplicate={200}, late={10, 20})
    acc = sample_accounting(parse_dump(text))
    assert acc["lost"] == 3
    assert acc["duplicated"] == 1
    assert acc["late"] == 2
    assert acc["produced"] == 400


def test_rate_comes_from_edge_times_not_the_nominal():
    accel = ringdown([600], [1.0], [0.02], n=3000)
    acc = sample_accounting(parse_dump(make_dump(accel, drop={700})))
    assert acc["rate_hz"] == pytest.approx(RATE_HZ, rel=2e-5)


@pytest.mark.parametrize("f_true, tol_hz", [(150.0, 1.5), (320.0, 1.5), (612.0, 1.5),
                                            # 57 Hz under Nyquist: the mode's mirror
                                            # image leaks into it. Measured 2.3 Hz
                                            # (0.3%); irrelevant to a 500 Hz verdict.
                                            (850.0, 3.0)])
def test_finds_a_single_mode_at_its_true_frequency(f_true, tol_hz):
    res = analyse(parse_dump(make_dump(ringdown([f_true], [3.0], [0.02]))))
    assert res.peaks[0].hz == pytest.approx(f_true, abs=tol_hz)


def test_two_modes_ranked_by_strength_and_rate_error_does_not_leak_in():
    """A 1.1% rate error would put 612 Hz at 605; the measured rate must be used."""
    res = analyse(parse_dump(make_dump(ringdown([612, 140], [3.0, 0.8], [0.02, 0.03]))))
    assert res.peaks[0].hz == pytest.approx(612, abs=1.5)
    assert any(abs(p.hz - 140) < 1.5 for p in res.peaks[1:])


def test_verdict_bands_follow_the_spec():
    rigid = analyse(parse_dump(make_dump(ringdown([700], [3.0], [0.02]))))
    soft = analyse(parse_dump(make_dump(ringdown([120], [3.0], [0.02]))))
    between = analyse(parse_dump(make_dump(ringdown([350], [3.0], [0.02]))))
    assert rigid.verdict.startswith("RIGID")
    assert soft.verdict.startswith("COMPLIANT")
    assert between.verdict.startswith("BETWEEN")


def test_impact_is_located():
    res = analyse(parse_dump(make_dump(ringdown([600], [3.0], [0.02], impact_at=4100))))
    assert abs(res.impact_index - 4100) <= 3


def test_clipping_is_counted():
    a = ringdown([600], [30.0], [0.02])  # 30 g swings, full scale is 16
    res = analyse(parse_dump(make_dump(a)))
    assert res.clipped > 0


def test_no_strike_says_so():
    a = ringdown([600], [0.0], [0.02])
    res = analyse(parse_dump(make_dump(a)))
    assert res.verdict.startswith("NO STRIKE")
