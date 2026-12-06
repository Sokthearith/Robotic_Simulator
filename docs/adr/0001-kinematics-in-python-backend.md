# ADR-0001: Kinematics runs in the Python backend

- **Status:** Accepted
- **Date:** 2026-12-06
- **Deciders:** project owner

## Context
FK/IK can run either in the browser (TypeScript) or in the local Python
backend. v4 already computes IK and FK in Python and draws in Three.js, and a
self-test confirms the two agree to < 0.001 mm. The backend must exist anyway
for hardware access. In hardware mode it needs kinematics too: to turn encoder
readings into poses and to check workspace and collision limits before it
commands a real motor.

## Options considered
1. **Python backend.** One implementation shared by simulation, hardware and
   safety checks. It reuses the tested v4 solvers and fits researchers' tools
   (numpy, scipy). Cost: users must run the Python app even to simulate, and a
   pure static-website demo isn't possible.
2. **Browser (TypeScript).** Works as a plain web page with nothing installed.
   Cost: the backend would either have no kinematics (so it can't check
   commands for safety) or need a second implementation kept in sync.
3. **Both.** Maximum reach, but two implementations to maintain forever.

## Decision
Option 1. The project owner confirmed a zero-install web demo isn't a goal and
running the Python app is fine.

## Consequences
- One source of truth for FK/IK, used by simulation, hardware and safety checks.
- The frontend is a renderer and input device. It applies joint values to its
  scene graph but never solves kinematics.
- Every interaction goes through localhost (about 1–5 ms round trip). That's
  fine for UI rates; real-time loops are on the MCU ([ADR-0006](0006-real-time-control-on-microcontroller.md)).
- The backend may use numpy. This drops v4's "no dependencies" property,
  which the installer will handle.
- Kinematics functions must be pure and fast enough for 60 Hz interactive IK
  on a 6–7 DOF chain.

## Revisit if
A browser-only demo becomes a goal. In that case consider compiling the
Python kinematics to WebAssembly (e.g. Pyodide) rather than a second implementation.
