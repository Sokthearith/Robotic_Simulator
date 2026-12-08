"""P5-T2: the low-pass and Kalman filters.

Acceptance (docs/PLAN-phase-5.md, Step 2): the low-pass attenuates a tone at
10× its cutoff by ≥ 19 dB; the Kalman velocity's RMS error on a noisy
ramp-and-sine (σ = 1 encoder count) is ≤ ⅓ of the finite difference's; each
function runs on 30,000 samples in < 50 ms.
"""

from __future__ import annotations

import math
import os
import time

import numpy as np
import pytest

from robotic_simulator import analysis
from robotic_simulator.analysis.filters import _kalman, kalman_velocity, low_pass, r_from_resolution

FS = 1000.0
DT = 1.0 / FS
CPR = 4096  # a 1024-line quadrature encoder
COUNT = 2 * math.pi / CPR


def tone_gain_db(y_in: np.ndarray, y_out: np.ndarray) -> float:
    """Output over input amplitude in dB, on the middle half (away from the ends)."""
    n = len(y_in)
    mid = slice(n // 4, 3 * n // 4)
    return 20 * math.log10(np.std(y_out[mid]) / np.std(y_in[mid]))


@pytest.mark.parametrize("cutoff", [2.0, 10.0, 25.0])
def test_a_tone_at_10x_the_cutoff_drops_at_least_19_db(cutoff: float) -> None:
    t = np.arange(0.0, 4.0, DT)
    y = np.sin(2 * math.pi * 10 * cutoff * t)
    once = tone_gain_db(y, low_pass(t, y, cutoff, zero_phase=False))
    both = tone_gain_db(y, low_pass(t, y, cutoff))
    assert once <= -19.0
    assert both <= -38.0  # forward and backward: twice the attenuation
    assert both == pytest.approx(2 * once, abs=0.2)


def test_the_passband_and_the_corner() -> None:
    t = np.arange(0.0, 20.0, DT)
    slow = np.sin(2 * math.pi * 0.1 * t)
    assert tone_gain_db(slow, low_pass(t, slow, 10.0, zero_phase=False)) > -0.01
    corner = np.sin(2 * math.pi * 10.0 * t)
    assert tone_gain_db(corner, low_pass(t, corner, 10.0, zero_phase=False)) == pytest.approx(
        -3.0, abs=0.2
    )


def test_zero_phase_has_no_delay_and_starts_settled() -> None:
    t = np.arange(0.0, 2.0, DT)
    y = 1.0 + np.sin(2 * math.pi * 1.0 * t)
    fwd = low_pass(t, y, 20.0, zero_phase=False)
    zp = low_pass(t, y, 20.0)
    mid = slice(500, 1500)
    ref = y[mid] - y[mid].mean()

    def lag(out: np.ndarray) -> int:
        """Samples by which ``out`` trails ``y`` (cross-correlation peak)."""
        return int(np.argmax(np.correlate(out[mid] - out[mid].mean(), ref, "full"))) - (
            len(ref) - 1
        )

    assert lag(fwd) >= 7  # about RC = 8 ms at 20 Hz
    assert lag(zp) == 0
    flat = np.full(100, 3.5)
    assert np.allclose(low_pass(np.arange(100) * DT, flat, 5.0), 3.5)  # no start-up transient


def test_uneven_sample_times_filter_like_even_ones() -> None:
    rng = np.random.default_rng(5)
    t = np.cumsum(rng.uniform(0.5 * DT, 1.5 * DT, 8000))
    y = np.sin(2 * math.pi * 1.0 * t)
    out = low_pass(t, y, 50.0)
    assert np.max(np.abs(out - y)[1000:-1000]) < 0.01  # 1 Hz through a 50 Hz low-pass


def noisy_ramp_and_sine(seed: int = 6) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Position (rad) with σ = 1 count of noise, and the true velocity."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, 10.0, DT)
    true_pos = 0.5 * t + 0.3 * np.sin(2 * math.pi * 0.5 * t)
    true_vel = 0.5 + 0.3 * 2 * math.pi * 0.5 * np.cos(2 * math.pi * 0.5 * t)
    return t, true_pos + rng.normal(0.0, COUNT, len(t)), true_vel


def test_kalman_velocity_beats_the_finite_difference_3x() -> None:
    t, z, true_vel = noisy_ramp_and_sine()
    # Acceleration up to 0.3·π² ≈ 3 rad/s²: allow about that as process noise.
    _, vel = kalman_velocity(t, z, q=10.0, r=COUNT**2)
    fd = np.gradient(z, t)
    settled = slice(500, None)  # after the first half second
    rms_kalman = np.sqrt(np.mean((vel - true_vel)[settled] ** 2))
    rms_fd = np.sqrt(np.mean((fd - true_vel)[settled] ** 2))
    assert rms_kalman <= rms_fd / 3
    for seed in range(5):  # not one lucky noise draw
        t, z, true_vel = noisy_ramp_and_sine(seed)
        _, vel = kalman_velocity(t, z, q=10.0, r=COUNT**2)
        assert (
            np.sqrt(np.mean((vel - true_vel)[settled] ** 2))
            <= np.sqrt(np.mean((np.gradient(z, t) - true_vel)[settled] ** 2)) / 3
        )


def test_kalman_position_is_smoother_than_the_measurement() -> None:
    t, z, _ = noisy_ramp_and_sine()
    pos, _ = kalman_velocity(t, z, q=10.0, r=COUNT**2)
    true_pos = 0.5 * t + 0.3 * np.sin(2 * math.pi * 0.5 * t)
    assert np.sqrt(np.mean((pos - true_pos)[500:] ** 2)) < 0.7 * COUNT


def test_kalman_follows_a_constant_velocity_exactly_without_noise() -> None:
    t = np.arange(0.0, 2.0, DT)
    pos, vel = kalman_velocity(t, 1.0 + 2.0 * t, q=1.0, r=1e-6)
    assert vel[-1] == pytest.approx(2.0, rel=1e-6)
    assert pos[-1] == pytest.approx(1.0 + 2.0 * t[-1], rel=1e-9)
    assert pos[0] == 1.0 and vel[0] == 0.0  # starts at the first sample, at rest


def test_converged_gains_give_the_same_answer_as_the_full_recursion() -> None:
    """Even sampling stops computing the gains once they settle; nothing changes."""
    t, z, _ = noisy_ramp_and_sine()
    p11 = 1.0
    held = _kalman(t, z, 10.0, COUNT**2, p11, settle=True)
    full = _kalman(t, z, 10.0, COUNT**2, p11, settle=False)
    for a, b in zip(held, full, strict=True):
        assert np.max(np.abs(np.subtract(a, b))) <= 1e-12 * np.max(np.abs(b))
    # The public function takes the held path for even sampling.
    pos, vel = kalman_velocity(t, z, q=10.0, r=COUNT**2)
    assert len(pos) == len(vel) == len(t)


def test_kalman_with_one_sample_and_uneven_times() -> None:
    pos, vel = kalman_velocity([0.0], [0.25], q=1.0, r=1.0)
    assert pos.tolist() == [0.25] and vel.tolist() == [0.0]
    rng = np.random.default_rng(8)
    t = np.cumsum(rng.uniform(0.5 * DT, 1.5 * DT, 4000))
    _, vel = kalman_velocity(t, -0.7 * t, q=1.0, r=1e-8)
    assert vel[-1] == pytest.approx(-0.7, rel=1e-4)


def test_r_from_resolution() -> None:
    assert r_from_resolution(CPR) == pytest.approx(COUNT**2 / 12)
    # Rounding to whole counts has exactly that variance.
    rng = np.random.default_rng(9)
    x = rng.uniform(0.0, 2 * math.pi, 200_000)
    rounded = np.round(x / COUNT) * COUNT
    assert np.var(rounded - x) == pytest.approx(r_from_resolution(CPR), rel=0.02)


@pytest.mark.parametrize(
    ("call", "reason"),
    [
        (lambda: low_pass([0.0, 1.0], [0.0, 1.0], 0.0), "cutoff"),
        (lambda: low_pass([0.0, 1.0], [0.0, 1.0], math.nan), "cutoff"),
        (lambda: low_pass([1.0, 0.0], [0.0, 1.0], 1.0), "increasing"),
        (lambda: low_pass([0.0, 1.0], [0.0], 1.0), "shape"),
        (lambda: kalman_velocity([0.0, 1.0], [0.0, 1.0], q=0.0, r=1.0), "process noise"),
        (lambda: kalman_velocity([0.0, 1.0], [0.0, 1.0], q=1.0, r=-1.0), "measurement noise"),
        (lambda: kalman_velocity([], [], q=1.0, r=1.0), "at least 1"),
        (lambda: r_from_resolution(0), "counts per revolution"),
    ],
)
def test_bad_input_is_refused_in_plain_words(call, reason: str) -> None:
    with pytest.raises(ValueError, match=reason):
        call()


def test_the_package_exports_them() -> None:
    assert analysis.low_pass is low_pass
    assert analysis.kalman_velocity is kalman_velocity
    assert analysis.r_from_resolution is r_from_resolution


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
    t = np.arange(30_000) * DT
    y = np.sin(t)
    assert _best_ms(lambda: low_pass(t, y, 5.0)) < 50  # zero-phase: two passes
    assert _best_ms(lambda: kalman_velocity(t, y, q=1.0, r=1e-6)) < 50
    # Real device clocks are never exactly even: whole microseconds, a little
    # jitter, so the gains are computed for every sample.
    rng = np.random.default_rng(9)
    jittery = np.round((t * 2.0 + rng.uniform(-5e-6, 5e-6, len(t))) * 1e6) / 1e6
    assert _best_ms(lambda: kalman_velocity(jittery, y, q=1.0, r=1e-6)) < 50
