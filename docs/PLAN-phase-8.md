# 🎨 Phase 8: The new UI (Studio)

> **Status: 📋 planned.** The owner picked a **new design** in the
> **Studio** direction on 2026-12-09. Short on purpose: simplest version,
> two builders at a time, each runs only its own tests, the full suite once
> at the end (owner's rules).

## What Studio is

- **Look:** dark by default (3D reads better on dark), with a light theme.
  Calm slate surfaces, one indigo accent, status colours always with an icon
  and text. Flat panels, thin borders, generous spacing, one font family
  plus a mono for numbers.
- **Robot first:** the 3D view takes most of the screen; panels are slim
  and collapse.
- **Friendly:** a *Next step* hint per place for beginners, ⓘ tooltips for
  robotics terms (glossary), a Basic/Advanced switch.
- **Safe:** STOP and the Simulate/Hardware switch are always in the top bar;
  *Enable motors* next to them in hardware mode (SAFETY.md unchanged).

## Layout ([ADR-0031](adr/0031-one-app-shell.md), Proposed)

One app, four places in a left rail; the right panel changes with the place.

| Place | What lives there |
|---|---|
| **Build** | Robot builder, D-H table, kinematic diagram, URDF import/export (today's `editor.html`) |
| **Simulate** | Joints, IK target, paths, programs, charts, jog, workspace cloud, views |
| **Hardware** | Connect wizard, hardware setup v2 with wiring, profile, Enable motors |
| **Lab** | Telemetry graphs, PID tuning, step tests; later the motor lab and calibration wizard |

Top bar: robot picker · Simulate/Hardware · Enable motors · STOP · theme ·
help. Status bar: mode, connection, fps, IK time, faults. Routes `#/build`,
`#/simulate`, `#/hardware`, `#/lab`; `editor.html` redirects to `#/build`.

## Steps

| Step | What | Who |
|---|---|---|
| S1 | **Shell and design tokens:** new `styles.css` tokens for Studio (dark and light), the top bar, left rail, right panel, status bar, router, Basic/Advanced, hint and tooltip components; `docs/UI_DESIGN.md` rewritten for Studio | one builder, first |
| S2 | **Build and Simulate places:** move the editor and the simulation panels into the shell, restyled | builder 1 |
| S3 | **Hardware and Lab places:** connect wizard, hardware setup, telemetry and tuning into the shell, restyled | builder 2 |
| S4 | *(optional, the Phase 7 follow-up)* **Motor lab and calibration wizard** in Lab, with SAFETY.md rules 11 and 12 and the servo enable dialog | after S2/S3, if the owner says go |

No backend change in S1–S3. No new dependency (Tailwind and three are
already in). The feature modules stay; only their mounting and styles change.

## Done when

- Every feature reachable today is reachable in the new shell (a checklist
  in the S1 hand-off); nothing computes kinematics in the browser.
- Dark and light themes; axe 0 violations in both; keyboard reaches every
  control; STOP always visible and on `Space` in hardware mode.
- Works at 1440 and 1280 wide; below 1024 the panels become drawers.
- The existing Playwright specs pass after their selectors move (one spec
  per place for the new flows); the full suite passes once at the end.

## Rough time

About a day of builder time (6–10 hours) for S1–S3; S4 adds about an hour
and a half.
