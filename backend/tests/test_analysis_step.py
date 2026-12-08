"""P5-T2: step metrics and tracking error against closed-form answers.

Acceptance (docs/PLAN-phase-5.md, Step 2): on analytic second-order step
responses (ζ = 0.2, 0.5, 0.7, 1.0; ωn = 10 rad/s; 1 kHz samples) the
overshoot is within 0.5 % of ``exp(−πζ/√(1−ζ²))``, and the settling and rise
times are within one sample of the closed-form response evaluated on a 1 µs
grid. A response that never settles reports ``settling_time = None``. Each
function runs on 30,000 samples in < 50 ms.
"""

from __future__ import annotations

import math
import os
import time

import numpy as np
import pytest

from robotic_simulator import analysis
from robotic_simulator.analysis import StepMetrics, TrackingError
from robotic_simulator.analysis.step import step_metrics
from robotic_simulator.analysis.tracking import tracking_error

WN = 10.0
FS = 1000.0
SAMPLE = 1.0 / FS


def second_order(zeta: float, t: np.ndarray) -> np.ndarray:
    """The unit step response of ωn² / (s² + 2ζωn s + ωn²), for t >= 0."""
    if zeta < 1.0:
        wd = WN * math.sqrt(1.0 - zeta * zeta)
        return 1.0 - np.exp(-zeta * WN * t) * (
            np.cos(wd * t) + zeta / math.sqrt(1.0 - zeta * zeta) * np.sin(wd * t)
        )
    return 1.0 - np.exp(-WN * t) * (1.0 + WN * t)


def reference(zeta: float, band: float = 0.02) -> tuple[float, float, float | None]:
    """Rise time (10–90 %), settling time (band) and peak time on a 1 µs grid."""
    t = np.arange(0.0, 5.0, 1e-6)
    y = second_order(zeta, t)
    rise = t[np.argmax(y >= 0.9)] - t[np.argmax(y >= 0.1)]
    out = np.nonzero(np.abs(y - 1.0) > band)[0]
    settling = t[out[-1] + 1]
    peak = float(t[np.argmax(y)]) if zeta < 1.0 else None
    return float(rise), float(settling), peak


@pytest.mark.parametrize("zeta", [0.2, 0.5, 0.7, 1.0])
def test_second_order_step_matches_the_closed_form(zeta: float) -> None:
    # The step starts at 0.3 s, from 0.5 rad to 2.0 rad, with the value held before.
    t = np.arange(0.0, 5.3, SAMPLE)
    start, initial, target = 0.3, 0.5, 2.0
    y = initial + (target - initial) * second_order(zeta, np.clip(t - start, 0.0, None))
    m = step_metrics(t, y, target, start)

    overshoot = (
        100.0 * math.exp(-math.pi * zeta / math.sqrt(1.0 - zeta * zeta)) if zeta < 1 else 0.0
    )
    rise, settling, peak = reference(zeta)
    assert m.start == start and m.initial == pytest.approx(initial) and m.target == target
    assert m.overshoot == pytest.approx(overshoot, abs=0.5)
    assert m.rise_time is not None and abs(m.rise_time - rise) <= SAMPLE
    assert m.settling_time is not None and abs(m.settling_time - settling) <= SAMPLE
    if peak is None:
        assert m.peak_time is None and m.overshoot == 0.0
    else:
        assert m.peak_time is not None and abs(m.peak_time - peak) <= SAMPLE
    assert m.steady_state_error == pytest.approx(0.0, abs=1e-3 * (target - initial))
    assert m.band == 0.02


def test_a_step_down_measures_the_same_as_a_step_up() -> None:
    t = np.arange(0.0, 4.0, SAMPLE)
    up = step_metrics(t, second_order(0.5, t), 1.0, 0.0)
    down = step_metrics(t, 3.0 - 2.0 * second_order(0.5, t), 1.0, 0.0)
    assert down.initial == pytest.approx(3.0)
    assert down.overshoot == pytest.approx(up.overshoot, abs=1e-9)
    for a, b in [(up.rise_time, down.rise_time), (up.settling_time, down.settling_time)]:
        assert a is not None and b is not None and a == pytest.approx(b, abs=1e-9)


def test_a_response_that_never_settles_reports_none() -> None:
    t = np.arange(0.0, 3.0, SAMPLE)
    # Undamped: oscillates around the target for ever.
    y = 1.0 - np.cos(WN * t)
    m = step_metrics(t, y, 1.0, 0.0)
    assert m.settling_time is None
    assert m.overshoot == pytest.approx(100.0, abs=0.1)


def test_an_oscillation_that_ends_in_the_band_has_not_settled() -> None:
    """Undamped, and the recording happens to end as it passes the target."""
    t = np.arange(0.0, 4.8695, SAMPLE)
    y = 1.0 - np.cos(WN * t)
    assert abs(y[-1] - 1.0) < 0.02  # the last sample is in the band
    assert step_metrics(t, y, 1.0, 0.0).settling_time is None


def test_a_response_that_falls_short() -> None:
    """Never reaches 90 %: no rise time, no peak, no settling, and the error says how short."""
    t = np.arange(0.0, 2.0, SAMPLE)
    y = 0.8 * (1.0 - np.exp(-t / 0.1))
    m = step_metrics(t, y, 1.0, 0.0)
    assert m.rise_time is None and m.peak_time is None and m.settling_time is None
    assert m.overshoot == 0.0
    assert m.steady_state_error == pytest.approx(0.2, abs=1e-3)


def test_already_in_the_band_settles_at_once() -> None:
    t = np.arange(0.0, 1.0, SAMPLE)
    y = np.where(t <= 0.5, 0.0, 1.0)  # 0 at the step's start, 1 from the next sample
    m = step_metrics(t, y, 1.0, 0.5)
    # In the band from the first sample after the step: interpolated, 98 % of the way there.
    assert m.settling_time == pytest.approx(0.98 * SAMPLE, rel=1e-6)
    assert m.rise_time is not None and m.rise_time <= SAMPLE
    assert m.steady_state_error == 0.0


def test_a_start_between_samples_holds_the_value_before_it() -> None:
    """The step is asked for between two samples of a fast response: the
    starting value is the one held then, not a blend with the response."""
    t = np.arange(0.0, 1.0, SAMPLE)
    y = np.where(t < 0.5005, 0.0, np.where(t < 0.6, 1.1, 1.0))
    m = step_metrics(t, y, 1.0, 0.5005)
    assert m.initial == 0.0
    assert m.overshoot == pytest.approx(10.0, abs=1e-9)
    assert m.peak_time is not None and m.peak_time < SAMPLE


def test_the_band_is_a_parameter() -> None:
    t = np.arange(0.0, 5.0, SAMPLE)
    y = second_order(0.5, t)
    two = step_metrics(t, y, 1.0, 0.0)
    five = step_metrics(t, y, 1.0, 0.0, band=0.05)
    assert five.band == 0.05
    assert five.settling_time is not None and two.settling_time is not None
    assert abs(five.settling_time - reference(0.5, band=0.05)[1]) <= SAMPLE
    assert five.settling_time < two.settling_time


def test_uneven_sample_times() -> None:
    rng = np.random.default_rng(3)
    t = np.cumsum(rng.uniform(0.5e-3, 1.5e-3, 5000))
    t -= t[0]
    m = step_metrics(t, second_order(0.5, t), 1.0, 0.0)
    rise, settling, _ = reference(0.5)
    assert m.rise_time is not None and abs(m.rise_time - rise) <= 1.5e-3
    assert m.settling_time is not None and abs(m.settling_time - settling) <= 1.5e-3


def test_the_final_value_averages_a_little_noise() -> None:
    rng = np.random.default_rng(4)
    t = np.arange(0.0, 5.0, SAMPLE)
    y = second_order(1.0, t) + rng.normal(0.0, 1e-3, len(t))
    m = step_metrics(t, y, 1.0, 0.0, band=0.05)
    assert abs(m.steady_state_error) < 3e-4  # 250 samples averaged: σ/√250 ≈ 6e-5


@pytest.mark.parametrize(
    ("kwargs", "reason"),
    [
        ({"t": [0.0, 1.0], "y": [0.0, 1.0], "target": 0.0, "start": 0.0}, "no step"),
        ({"t": [0.0, 1.0], "y": [0.0, 1.0], "target": 1.0, "start": 2.0}, "after the last sample"),
        ({"t": [0.0, 1.0], "y": [0.0, 1.0], "target": 1.0, "start": 0.0, "band": 0.0}, "band"),
        ({"t": [0.0, 1.0], "y": [0.0, 1.0, 2.0], "target": 1.0, "start": 0.0}, "shape"),
        ({"t": [0.0, 0.0, 1.0], "y": [0.0, 1.0, 2.0], "target": 1.0, "start": 0.0}, "increasing"),
        ({"t": [0.0, 1.0], "y": [0.0, math.nan], "target": 1.0, "start": 0.0}, "missing"),
        ({"t": [0.0], "y": [0.0], "target": 1.0, "start": 0.0}, "at least 2"),
        ({"t": [0.0, 1.0], "y": [0.0, 1.0], "target": math.inf, "start": 0.0}, "finite"),
        ({"t": [1.0, 2.0], "y": [0.0, 1.0], "target": 1.0, "start": 0.5}, "before the first"),
    ],
)
def test_bad_input_is_refused_in_plain_words(kwargs: dict, reason: str) -> None:
    with pytest.raises(ValueError, match=reason):
        step_metrics(**kwargs)


def test_tracking_error() -> None:
    t = np.arange(0.0, 1.0, SAMPLE)
    setpoint = np.sin(2 * math.pi * t)
    position = setpoint - 0.01 * np.cos(2 * math.pi * 3 * t)
    e = tracking_error(t, setpoint, position)
    assert isinstance(e, TrackingError)
    assert e.samples == len(t)
    assert e.rms == pytest.approx(0.01 / math.sqrt(2), rel=1e-3)
    assert e.max_abs == pytest.approx(0.01, rel=1e-9)
    assert e.mean_abs == pytest.approx(0.01 * 2 / math.pi, rel=1e-3)
    one = tracking_error([0.0], [1.0], [0.5])
    assert (one.rms, one.max_abs, one.mean_abs, one.samples) == (0.5, 0.5, 0.5, 1)
    with pytest.raises(ValueError, match="at least 1"):
        tracking_error([], [], [])
    with pytest.raises(ValueError, match="shape"):
        tracking_error([0.0, 1.0], [0.0, 1.0], [0.0])


def test_the_package_exports_them() -> None:
    assert analysis.step_metrics is step_metrics
    assert analysis.tracking_error is tracking_error
    assert isinstance(step_metrics([0.0, 1.0], [0.0, 1.0], 1.0, 0.0), StepMetrics)


def _best_ms(fn, repeats: int = 10) -> float:
    """The best CPU time of ``repeats`` runs, ms (CPU time: other processes don't count)."""
    best = math.inf
    for _ in range(repeats):
        t0 = time.process_time()
        fn()
        best = min(best, time.process_time() - t0)
    return best * 1e3


# A machine running more than one job per core times nothing reliably, even in CPU
# time (shared cores, lower clocks). CI isn't that busy, so the budget holds there.
_BUSY = os.getloadavg()[0] > (os.cpu_count() or 1)


@pytest.mark.skipif(_BUSY, reason="the machine is too busy to time (load above the core count)")
def test_30000_samples_in_under_50_ms() -> None:
    t = np.arange(30_000) * SAMPLE
    y = second_order(0.5, t)
    assert _best_ms(lambda: step_metrics(t, y, 1.0, 0.0)) < 50
    assert _best_ms(lambda: tracking_error(t, y, 0.99 * y)) < 50
