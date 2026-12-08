"""System identification (P5-T3, ``analysis/sysid.py``).

The data comes from known plants, simulated here independently of the code
under test: exactly (zero-order hold) on a grid ten times finer than the
samples, with the dead time on that finer grid, then sampled and given
measurement noise at 30 dB SNR. Acceptance (Phase 5 plan Step 2): K and τ
within 5 %, θ within 2 samples, R² > 0.95, on 20 random plants; 30,000
samples in < 50 ms."""

from __future__ import annotations

import math
import statistics
import time

import numpy as np
import pytest

from robotic_simulator import analysis
from robotic_simulator.analysis import sysid
from robotic_simulator.analysis.sysid import fit_model

DT = 0.002  # 500 Hz, the default device telemetry rate
FINE = 10
SNR_DB = 30.0


def _steps(
    rng: np.random.Generator, n: int, dt: float, tau: float, *, alternate: bool = False
) -> np.ndarray:
    """Held levels, each a few τ long, after a quiet start. ``alternate``: the
    sign flips each time, as in a step test back and forth (a motor's position
    then stays in a range instead of drifting off)."""
    u = np.zeros(n)
    k = n // 20
    sign = 1.0
    while k < n:
        span = int(rng.uniform(3.0, 8.0) * tau / dt) + 1
        sign = -sign if alternate else rng.choice([-1.0, 1.0])
        u[k : k + span] = sign * rng.uniform(0.3, 1.0)
        k += span
    return u


def _noisy(rng: np.random.Generator, y: np.ndarray) -> np.ndarray:
    sigma = float(np.std(y)) / 10 ** (SNR_DB / 20)
    return y + rng.normal(0.0, sigma, len(y))


def fopdt_plant(k: float, tau: float, theta: float, u: np.ndarray, dt: float = DT) -> np.ndarray:
    """``K/(τs+1)·e^(−θs)`` driven by ``u`` held between samples, from rest."""
    h = dt / FINE
    fine_u = np.repeat(u, FINE)
    delay = round(theta / h)
    delayed = np.concatenate([np.zeros(delay), fine_u[: len(fine_u) - delay]])
    a = math.exp(-h / tau)
    out = np.empty(len(fine_u))
    state = 0.0
    for i, value in enumerate(delayed):
        out[i] = state
        state = a * state + k * (1.0 - a) * value
    return out[::FINE]


def dc_motor_plant(k: float, tau: float, u: np.ndarray, dt: float = DT) -> np.ndarray:
    """The position of ``K/(s(τs+1))`` driven by ``u`` held between samples, from rest."""
    h = dt / FINE
    a = math.exp(-h / tau)
    out = np.empty(len(u) * FINE)
    velocity = position = 0.0
    for i, value in enumerate(np.repeat(u, FINE)):
        out[i] = position
        position += k * value * h + (velocity - k * value) * tau * (1.0 - a)
        velocity = a * velocity + k * (1.0 - a) * value
    return out[::FINE]


def _random_plants(seed: int, count: int = 20) -> list[tuple[float, float, float]]:
    rng = np.random.default_rng(seed)
    return [
        (
            float(rng.uniform(0.5, 5.0) * rng.choice([-1.0, 1.0])),
            float(rng.uniform(0.02, 0.5)),
            float(rng.uniform(0.0, 0.05)),
        )
        for _ in range(count)
    ]


# ---------------------------------------------------------------------------
# Known plants
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(("k", "tau", "theta"), _random_plants(seed=11))
def test_fopdt_finds_k_tau_and_theta_of_a_random_plant(k: float, tau: float, theta: float) -> None:
    rng = np.random.default_rng(int(abs(k) * 1e6))
    n = 5000
    u = _steps(rng, n, DT, tau)
    y = _noisy(rng, fopdt_plant(k, tau, theta, u))
    fit = fit_model(np.arange(n) * DT, u, y, "fopdt")
    assert fit.model == "fopdt"
    assert fit.params["K"] == pytest.approx(k, rel=0.05)
    assert fit.params["tau"] == pytest.approx(tau, rel=0.05)
    assert abs(fit.params["theta"] - theta) <= 2 * DT
    assert fit.r2 > 0.95


@pytest.mark.parametrize(("k", "tau", "_theta"), _random_plants(seed=12))
def test_dc_motor_finds_k_and_tau_of_a_random_plant(k: float, tau: float, _theta: float) -> None:
    k *= 4.0  # a motor: a few rad/s per unit of output
    rng = np.random.default_rng(int(abs(k) * 1e6))
    n = 5000
    u = _steps(rng, n, DT, tau, alternate=True)
    y = _noisy(rng, dc_motor_plant(k, tau, u))
    fit = fit_model(np.arange(n) * DT, u, y, "dc_motor")
    assert fit.params["K"] == pytest.approx(k, rel=0.05)
    assert fit.params["tau"] == pytest.approx(tau, rel=0.05)
    assert set(fit.params) == {"K", "tau"}
    assert fit.r2 > 0.95


def test_fopdt_takes_an_offset_input_and_output() -> None:
    """Steady at u = 0.4 and y = 3 before the recording (a joint holding a load)."""
    rng = np.random.default_rng(3)
    n = 4000
    u = 0.4 + _steps(rng, n, DT, 0.1)
    y = 3.0 + _noisy(rng, fopdt_plant(2.0, 0.1, 0.01, u - 0.4))
    fit = fit_model(np.arange(n) * DT, u, y, "fopdt")
    assert fit.params["K"] == pytest.approx(2.0, rel=0.05)
    assert fit.params["tau"] == pytest.approx(0.1, rel=0.05)
    assert abs(fit.params["theta"] - 0.01) <= 2 * DT
    assert np.mean(fit.response.y[:100]) == pytest.approx(3.0, abs=0.05)


def test_dc_motor_takes_a_moving_start_and_an_offset_position() -> None:
    """The recording starts while the motor turns at 1.5 rad/s, at 2 rad."""
    rng = np.random.default_rng(4)
    n, k, tau = 4000, 6.0, 0.08
    u = _steps(rng, n, DT, tau, alternate=True)
    t = np.arange(n) * DT
    coasting = 1.5 * tau * (1.0 - np.exp(-t / tau))  # the initial velocity decaying
    y = _noisy(rng, 2.0 + coasting + dc_motor_plant(k, tau, u))
    fit = fit_model(t, u, y, "dc_motor")
    assert fit.params["K"] == pytest.approx(k, rel=0.05)
    assert fit.params["tau"] == pytest.approx(tau, rel=0.05)


def test_the_reviewers_late_step_case_noise_free() -> None:
    """#77 review (w1-sub): a step at the middle of the window fitted K ≈ 2e15."""
    t = np.arange(1000) * 0.002
    u = (t >= 1.0).astype(float)
    s = t - 1.0
    y = np.where(s > 0, 2.0 * (1 - np.exp(-s / 0.1)), 0.0)
    fit = fit_model(t, u, y, "fopdt")
    assert fit.params["K"] == pytest.approx(2.0, rel=0.01)
    assert fit.params["tau"] == pytest.approx(0.1, rel=0.02)
    assert fit.params["theta"] == pytest.approx(0.0, abs=2 * 0.002)
    assert fit.r2 > 0.999


@pytest.mark.parametrize("where", [0.5, 0.6, 0.7, 0.8, 0.85])
def test_fopdt_finds_a_plant_whose_input_first_changes_late(where: float) -> None:
    """The step anywhere in the window (a step test recorded around the step)."""
    k, tau, theta, n, dt = -2.11, 0.08, 0.042, 500, 0.002
    u = np.zeros(n)
    u[int(where * n) :] = 1.0
    rng = np.random.default_rng(int(where * 100))
    y = _noisy(rng, fopdt_plant(k, tau, theta, u, dt))
    fit = fit_model(np.arange(n) * dt, u, y, "fopdt")
    assert fit.params["K"] == pytest.approx(k, rel=0.05)
    assert fit.params["tau"] == pytest.approx(tau, rel=0.05)
    assert abs(fit.params["theta"] - theta) <= 2 * dt
    assert fit.r2 > 0.95


def test_unevenly_spaced_samples_are_resampled() -> None:
    """Telemetry timestamps jitter; the fit still finds the plant."""
    rng = np.random.default_rng(5)
    n = 4000
    u = _steps(rng, n, DT, 0.15)
    y = _noisy(rng, fopdt_plant(1.5, 0.15, 0.02, u))
    t = np.arange(n) * DT + rng.uniform(-0.2, 0.2, n) * DT
    fit = fit_model(t, u, y, "fopdt")
    assert fit.params["K"] == pytest.approx(1.5, rel=0.05)
    assert fit.params["tau"] == pytest.approx(0.15, rel=0.05)
    assert abs(fit.params["theta"] - 0.02) <= 2 * DT


def test_the_result_carries_units_and_the_response_on_the_data_time_base() -> None:
    rng = np.random.default_rng(6)
    n = 2000
    t = np.arange(n) * DT
    u = _steps(rng, n, DT, 0.05)
    fit = fit_model(t, u, fopdt_plant(3.0, 0.05, 0.0, u), "fopdt", y_unit="rad/s", u_unit="1")
    assert fit.units == {"K": "rad/s per 1", "tau": "s", "theta": "s"}
    assert fit.response.name == "model"
    assert fit.response.unit == "rad/s"
    assert np.array_equal(fit.response.t, t)
    assert len(fit.response.y) == n
    assert fit.r2 > 0.999  # no noise
    motor = fit_model(t, u, dc_motor_plant(3.0, 0.05, u), "dc_motor", y_unit="rad")
    assert motor.units == {"K": "rad/s per 1", "tau": "s"}


def test_the_package_exports_fit_model() -> None:
    assert analysis.fit_model is fit_model


# ---------------------------------------------------------------------------
# Data that can't give a model
# ---------------------------------------------------------------------------
def _ramp(n: int = 100) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    t = np.arange(n) * DT
    u = np.where(t > t[n // 4], 1.0, 0.0)
    return t, u, np.cumsum(u) * DT


@pytest.mark.parametrize(
    ("change", "reason"),
    [
        (lambda t, u, y: (t[:10], u[:10], y[:10]), "too short: 10 samples"),
        (lambda t, u, y: (t, np.zeros_like(u), y), "the input doesn't change"),
        (lambda t, u, y: (t, u * 1e-300, y), "the input doesn't change"),
        (lambda t, u, y: (t, u, np.full_like(y, 0.3)), "the output doesn't change"),
        (lambda t, u, y: (t[::-1], u, y), "the times must increase"),
        (lambda t, u, y: (t, u, np.where(t > 0.1, np.nan, y)), "non-finite"),
        (lambda t, u, y: (t, u[:-1], y), "the same length"),
    ],
)
def test_data_that_cant_give_a_model_is_refused_with_a_plain_reason(
    change: object, reason: str
) -> None:
    t, u, y = change(*_ramp())  # type: ignore[operator]
    for model in ("fopdt", "dc_motor"):
        with pytest.raises(ValueError, match=reason):
            fit_model(t, u, y, model)  # type: ignore[arg-type]


def test_an_unknown_model_is_refused() -> None:
    with pytest.raises(ValueError, match="unknown model 'pid'"):
        fit_model(*_ramp(), "pid")  # type: ignore[arg-type]


# ---------------------------------------------------------------------------
# Speed
# ---------------------------------------------------------------------------
def _exact_lag(k: float, tau: float, u: np.ndarray) -> np.ndarray:
    """Like ``fopdt_plant`` without the finer grid: enough to time 30,000 samples."""
    a = math.exp(-DT / tau)
    out = np.empty(len(u))
    state = 0.0
    for i, value in enumerate(u):
        out[i] = state
        state = a * state + k * (1.0 - a) * value
    return out


@pytest.mark.parametrize("model", ["fopdt", "dc_motor"])
def test_30000_samples_are_fitted_in_under_50_ms(model: str) -> None:
    rng = np.random.default_rng(7)
    n = 30_000
    u = _steps(rng, n, DT, 0.1)
    velocity = _exact_lag(4.0, 0.1, u)
    y = velocity if model == "fopdt" else np.cumsum(velocity) * DT
    t = np.arange(n) * DT
    y = _noisy(rng, y)
    times = []
    for _ in range(5):
        t0 = time.perf_counter()
        fit_model(t, u, y, model)  # type: ignore[arg-type]
        times.append(time.perf_counter() - t0)
    assert statistics.median(times) < 0.050


def test_the_fft_sizes_are_small_primes_only() -> None:
    for minimum in (1, 7, 3998, 89_998):
        size = sysid._fast_size(minimum)
        assert size >= minimum
        rest = size
        for p in (2, 3, 5):
            while rest % p == 0:
                rest //= p
        assert rest == 1
    assert sysid._fast_size(89_998) == 90_000
