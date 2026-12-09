"""
Step-response metrics for PID tuning (pure functions, no hardware).

Given the samples recorded around a step command, compute the classic numbers
a control engineer looks at:

    rise time       10 % -> 90 % of the step (s)
    overshoot       how far the response went past the target (% of the step)
    peak time       when the largest excursion happened (s after the step)
    settling time   last time the response was outside +/- band of the target (s)
    steady error    target - average of the final 10 % of the record
    IAE             integral of |target - response| dt  (rad * s)

All times are relative to the step instant t0. Works for steps up or down.
"""

from typing import Any, Dict, List, Optional, Sequence


def _first_crossing(times: Sequence[float], values: Sequence[float], level: float) -> Optional[float]:
    """First time the (normalised, rising) response reaches `level`, interpolated."""
    for i in range(1, len(values)):
        a, b = values[i - 1], values[i]
        if a < level <= b:
            span = b - a
            frac = (level - a) / span if span else 0.0
            return times[i - 1] + frac * (times[i] - times[i - 1])
        if i == 1 and a >= level:
            return times[0]
    return None


def step_metrics(times: Sequence[float], response: Sequence[float], t0: float, start: float,
                 target: float, band: float = 0.02) -> Dict[str, Any]:
    """Metrics of `response(times)` to a step from `start` to `target` at time `t0`.

    `band` is the settling band as a fraction of the step size (0.02 = 2 %).
    Samples before t0 are ignored. Returns None for metrics that cannot be
    measured (for example a response that never reaches 90 %).
    """
    pairs = [(t - t0, y) for t, y in zip(times, response) if y is not None and t >= t0]
    amplitude = target - start
    result: Dict[str, Any] = {
        "amplitude": amplitude,
        "samples": len(pairs),
        "rise_time": None,
        "overshoot_pct": None,
        "peak_time": None,
        "settling_time": None,
        "settled": False,
        "steady_state_error": None,
        "iae": None,
        "final_value": None,
    }
    if len(pairs) < 3 or abs(amplitude) < 1e-9:
        return result

    rel_t = [p[0] for p in pairs]
    sign = 1.0 if amplitude > 0 else -1.0
    # Normalised response: 0 at the start, 1 at the target, rising in both directions
    norm = [(y - start) / amplitude for _, y in pairs]

    t10 = _first_crossing(rel_t, norm, 0.1)
    t90 = _first_crossing(rel_t, norm, 0.9)
    if t10 is not None and t90 is not None:
        result["rise_time"] = max(0.0, t90 - t10)

    peak_index = max(range(len(norm)), key=lambda i: norm[i])
    result["overshoot_pct"] = max(0.0, (norm[peak_index] - 1.0) * 100.0)
    result["peak_time"] = rel_t[peak_index]

    tail = max(3, len(pairs) // 10)
    final = sum(y for _, y in pairs[-tail:]) / tail
    result["final_value"] = final
    result["steady_state_error"] = target - final

    tolerance = abs(band * amplitude)
    outside = [i for i, (_, y) in enumerate(pairs) if abs(y - target) > tolerance]
    if not outside:
        result["settling_time"] = 0.0
        result["settled"] = True
    elif outside[-1] < len(pairs) - 1:
        result["settling_time"] = rel_t[outside[-1] + 1]
        result["settled"] = True
    # else: still outside the band at the end of the record -> not settled

    iae = 0.0
    for i in range(1, len(pairs)):
        dt = rel_t[i] - rel_t[i - 1]
        e0 = abs(target - pairs[i - 1][1])
        e1 = abs(target - pairs[i][1])
        iae += 0.5 * (e0 + e1) * dt
    result["iae"] = iae
    result["direction"] = "up" if sign > 0 else "down"
    return result


def find_step_time(times: Sequence[float], setpoints: Sequence[Optional[float]], target: float,
                   tolerance: float) -> Optional[float]:
    """First sample time at which the reported setpoint reached the step target."""
    for t, value in zip(times, setpoints):
        if value is not None and abs(value - target) <= tolerance:
            return t
    return None


def tuning_hints(metrics: Dict[str, Any], kind: str) -> List[str]:
    """Plain-language suggestions from the metrics (rules of thumb, not a guarantee)."""
    hints: List[str] = []
    overshoot = metrics.get("overshoot_pct")
    settled = metrics.get("settled")
    sse = metrics.get("steady_state_error")
    amplitude = abs(metrics.get("amplitude") or 0.0)
    if metrics.get("rise_time") is None:
        hints.append("The joint never reached 90 % of the step: raise kp (or check the motor is enabled and not blocked).")
        return hints
    p, i, d = ("pos_gain", "vel_int_gain", "vel_gain") if kind == "odrive" else ("kp", "ki", "kd")
    if overshoot is not None and overshoot > 20:
        hints.append(f"Large overshoot ({overshoot:.0f} %): lower {p} or raise {d}.")
    elif overshoot is not None and overshoot > 5:
        hints.append(f"Some overshoot ({overshoot:.0f} %): a little more {d} or a little less {p} will damp it.")
    if not settled:
        hints.append("Not settled within the record: it oscillates or creeps. Reduce the gain or record longer.")
    if sse is not None and amplitude > 0 and abs(sse) > 0.02 * amplitude:
        hints.append(f"Steady-state error {abs(sse) / amplitude * 100:.1f} % of the step: add some {i} (integral).")
    if overshoot is not None and overshoot < 1 and settled and (metrics.get("rise_time") or 0) > 0.5:
        hints.append(f"Slow but clean: you can raise {p} for a faster response.")
    if not hints:
        hints.append("Good response: fast, little overshoot, settles inside the band.")
    return hints
