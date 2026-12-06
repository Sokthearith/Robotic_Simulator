# ADR-0006: Real-time control runs only on the microcontroller

- **Status:** Accepted (required by PROJECT_SPEC.md §3D and §8)
- **Date:** 2026-12-06

## Context
Position and velocity loops for steppers, BLDC and DC motors need consistent
timing of about 1–20 kHz. Neither the browser nor a Python process on a
desktop OS can guarantee that. USB serial and Wi-Fi add variable latency.

## Decision
- The **firmware** runs all feedback loops (PID, step generation, current
  control), enforces joint and actuator limits, runs watchdogs, and performs
  safe stops on its own.
- The **backend** sends setpoints and trajectory points at 50–200 Hz, and
  receives telemetry. It never closes a control loop over the link.
- The **browser** only displays, analyzes and sends user intent.

## Consequences
- The device must stay safe if the link drops: a watchdog stops motion.
- PID gains are *parameters sent to* the device, not code running on the host.
- Trajectory smoothness depends on the device's interpolation between
  setpoints. The protocol needs timestamped or rate-tagged setpoints (Phase 3/5).
- System identification and step-response tools (Phase 5) ask the *device* to
  run the experiment and stream the results back.

## Revisit if
Never for safety-critical loops. Slow, non-critical outer loops (e.g. visual
servoing at 10 Hz) may run on the host, and must say so explicitly.
