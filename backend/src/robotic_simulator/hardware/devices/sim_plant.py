"""Simulated motor dynamics for FakeDevice (P5-T4): a DC motor under a PID loop.

A FakeDevice started with ``plant=True`` (``--plant`` on its command line)
runs one ``MotorSim`` per channel instead of the plain first-order lag. The
loop is what a board runs (ADR-0006): the channel's trajectory gives the
setpoint, the PID drives the motor, and the encoder measures it::

    setpoint ──► PID ──► u (−1 … 1) ──► motor ──► θ ──► encoder ──► measured position
                  ▲                                                   │
                  └───────────────────────────────────────────────────┘

**The motor**, at the output shaft, per unit inertia (``J = 1``, so the
parameters are accelerations):

    θ̈ = k·u − b·θ̇ − friction

``k`` (``torque``) is the acceleration at full output, ``b`` (``damping``)
the viscous term (the mechanical time constant is ``1/b``) and the friction
is Coulomb friction, with stiction: a motor at rest stays at rest while
``|k·u|`` is below it. The output ``u`` saturates at ±1. The encoder rounds
θ to its counts per revolution and may add noise.

**The controller** (``PidController``), in the units of the protocol: the
error in rad, the output in −1 … 1.

    u = kp·e + I − kd·ω̂,      I = ki·∫e dt, clamped to ±i_max

The derivative acts on the measurement (``ω̂``, the measured position's
rate, lightly filtered), not on the error, so a setpoint step gives no
derivative kick. Anti-windup: ``I`` stays within ±``i_max``, and stops
growing while the output is saturated in the direction it would push. New
gains (``SET_GAINS``, ADR-0011) take effect at the next step. The integrator
is kept, clamped to the new ``i_max``, so the output doesn't jump.

**Default gains** (``DEFAULT_GAINS``), for the default motor: ``kp`` 2.7,
``ki`` 2, ``kd`` 0.067, ``i_max`` 0.2. That gives ωn ≈ 40 rad/s and ζ ≈ 0.75,
so a small step overshoots by about 3 %. With ``kp`` doubled, ζ ≈ 0.53 and
the overshoot is over 10 %.
"""

from __future__ import annotations

import math
import random
from collections.abc import Mapping
from dataclasses import dataclass, field

GAIN_NAMES = ("kp", "ki", "kd", "i_max")
"""What ``SET_GAINS`` takes for a FakeDevice channel (its ``gains`` capability)."""

DEFAULT_GAINS: dict[str, float] = {"kp": 2.7, "ki": 2.0, "kd": 0.067, "i_max": 0.2}
"""Under 5 % overshoot on a small step with the default motor (module docstring)."""

VELOCITY_FILTER_S = 0.001
"""Time constant of the low-pass on the measured velocity the derivative uses (s)."""


@dataclass(frozen=True)
class MotorParams:
    """The simulated motor at the output shaft, per unit inertia."""

    torque: float = 600.0
    """Acceleration at full output, ``u = 1`` (rad/s²)."""
    damping: float = 20.0
    """Viscous damping (1/s): the mechanical time constant is 1/damping, 50 ms."""
    friction: float = 6.0
    """Coulomb friction (rad/s²), 1 % of full torque; also the stiction."""
    counts_per_rev: int = 16384
    """Encoder counts per output revolution; 0 for no quantisation."""
    noise: float = 0.0
    """Standard deviation of the measurement noise (rad)."""
    current_at_full_output: float = 2.0
    """The motor current at ``u = ±1`` (A), for the ``cur`` telemetry."""

    @property
    def top_speed(self) -> float:
        """The speed at full output without friction (rad/s)."""
        return self.torque / self.damping


@dataclass
class PidController:
    """``u = kp·e + I − kd·ω̂`` with anti-windup; output −1 … 1."""

    kp: float = DEFAULT_GAINS["kp"]
    ki: float = DEFAULT_GAINS["ki"]
    kd: float = DEFAULT_GAINS["kd"]
    i_max: float = DEFAULT_GAINS["i_max"]
    integral: float = 0.0
    """``I``: the integral term, in output units."""

    @property
    def gains(self) -> dict[str, float]:
        return {name: getattr(self, name) for name in GAIN_NAMES}

    def set_gains(self, gains: Mapping[str, float]) -> None:
        """Change some gains; the integrator is kept, clamped to the new ``i_max``."""
        unknown = sorted(set(gains) - set(GAIN_NAMES))
        if unknown:
            raise ValueError(f"unknown gain(s) {', '.join(unknown)}")
        for name, value in gains.items():
            setattr(self, name, float(value))
        self.integral = _clamp(self.integral, self.i_max)

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, velocity: float, dt: float) -> float:
        """One step: the output for this error and measured velocity."""
        proportional = self.kp * error
        derivative = -self.kd * velocity
        integral = _clamp(self.integral + self.ki * error * dt, self.i_max)
        wanted = proportional + integral + derivative
        if abs(wanted) > 1.0 and (wanted > 0) == (error > 0):
            # Saturated, and integrating would push further: hold the integrator.
            integral = self.integral
            wanted = proportional + integral + derivative
        self.integral = integral
        return _clamp(wanted, 1.0)


@dataclass
class MotorSim:
    """One motor, its encoder and its PID. ``step`` advances it by ``dt``."""

    params: MotorParams = field(default_factory=MotorParams)
    pid: PidController = field(default_factory=PidController)
    seed: int | None = None
    theta: float = 0.0
    """True shaft angle (rad)."""
    omega: float = 0.0
    """True shaft speed (rad/s)."""
    output: float = 0.0
    """The controller output last applied, −1 … 1."""
    offset: float = 0.0
    """Added to the encoder reading (``SET_ZERO``)."""
    position: float = 0.0
    """What the encoder reads (rad)."""
    velocity: float = 0.0
    """The measured velocity (rad/s): the filtered rate of ``position``."""
    direction: float = 1.0
    """Phase 7: −1 for a motor wired backwards (it turns against its command)."""

    def __post_init__(self) -> None:
        self._random = random.Random(self.seed)
        self.position = self._measure()

    @property
    def current(self) -> float:
        return abs(self.output) * self.params.current_at_full_output

    def zero(self, position: float) -> None:
        """Make the encoder read ``position`` here (``SET_ZERO``)."""
        self.offset += position - self.position
        self.position = position

    def step(
        self,
        dt: float,
        setpoint: float | None,
        *,
        stalled: bool = False,
        measured: float | None = None,
        measured_vel: float | None = None,
        output: float | None = None,
    ) -> None:
        """Advance ``dt`` seconds. ``setpoint`` None: the controller is off
        (disabled) and the motor coasts. ``stalled``: the shaft is held still.
        Phase 7: ``measured``/``measured_vel`` are what the PID follows instead
        of this encoder (a joint encoder, or a miswired one); ``output`` runs
        the motor open loop at that output (``TEST_MOVE``), the PID off."""
        if output is not None:
            self.output = _clamp(output, 1.0)
            self.pid.reset()
        elif setpoint is None:
            self.output = 0.0
            self.pid.reset()
        else:
            pos = self.position if measured is None else measured
            vel = self.velocity if measured_vel is None else measured_vel
            self.output = self.pid.update(setpoint - pos, vel, dt)
        if stalled:
            self.omega = 0.0
        else:
            self._move(dt)
        before = self.position
        self.position = self._measure()
        rate = (self.position - before) / dt
        self.velocity += (rate - self.velocity) * dt / (VELOCITY_FILTER_S + dt)

    def move_by(self, delta: float) -> None:
        """Turn the shaft by hand (the ``turn`` hook): no dynamics."""
        self.theta += delta
        self.position = self._measure()

    def _move(self, dt: float) -> None:
        p = self.params
        drive = p.torque * self.output * self.direction
        if self.omega == 0.0 and abs(drive) <= p.friction:
            return  # stiction holds it
        moving = self.omega if self.omega != 0.0 else drive
        accel = drive - p.damping * self.omega - math.copysign(p.friction, moving)
        omega = self.omega + accel * dt
        if self.omega != 0.0 and (omega > 0) != (self.omega > 0) and abs(drive) <= p.friction:
            omega = 0.0  # friction stops it; it doesn't reverse
        self.theta += 0.5 * (self.omega + omega) * dt
        self.omega = omega

    def _measure(self) -> float:
        p = self.params
        angle = self.theta
        if p.counts_per_rev > 0:
            count = 2.0 * math.pi / p.counts_per_rev
            angle = round(angle / count) * count
        if p.noise > 0:
            angle += self._random.gauss(0.0, p.noise)
        return angle + self.offset


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))
