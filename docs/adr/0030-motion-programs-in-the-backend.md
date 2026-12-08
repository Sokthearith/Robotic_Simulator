# ADR-0030: Motion planning and programs in the backend; programs run in the simulator only

- **Status:** Accepted. Simulator only: **by the owner** (2026-12-08). The rest: by
  delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** project owner (where programs run), coordinator by delegation (the rest)

## Context
v7.4's Simulation 2.0 plans trapezoid and quintic joint moves, Cartesian
linear moves (IK every few mm, orientation slerp) and **programs**
(waypoints, joint or linear segments, speed %, dwell), all in browser
JavaScript. Kinematics lives in Python ([ADR-0001](0001-kinematics-in-python-backend.md)),
and real-time control lives on the device ([ADR-0006](0006-real-time-control-on-microcontroller.md)).

## Decision
- A new backend package `motion/`: profiles (trapezoid, quintic), a
  synchronised joint move with velocity and acceleration limits, a linear
  move (IK every 5 mm or 2°, the previous solution as the seed; it fails with
  the reason and the distance done when IK breaks or a limit is hit), a
  program as one timeline, and an analysis (joint positions and speeds, tool
  speed, path length, peak speed, CSV). Every plan is checked for collisions
  along the way before it plays (first collision time).
- `SimulatedJoints` plays a plan; the state stream carries it at 60 Hz.
- **Programs run in the simulator only (owner, 2026-12-08).** In hardware
  mode `program.run` is refused (`SIM_ONLY`); moves on hardware stay one
  target at a time, through the existing checks. A linear move is a
  program of one segment, so it is simulator only too.
- Programs are saved and loaded as JSON (`program-0.1`, joint values in SI,
  the robot's name and joint names; a program for another robot is refused).

## Consequences
- The browser draws and edits; it never interpolates poses.
- Streaming setpoints to hardware stays out of scope (a future ADR with a SAFETY.md review).
- Follow-up: P7-T2, P7-T3, P7-T10.

## Revisit if
The owner wants programs on real hardware.
