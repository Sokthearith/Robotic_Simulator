# Phase 8 checklist: where every feature lives now

> S1 hand-off (2026-12-09). Every feature reachable before Phase 8 is
> reachable in the Studio shell; this lists **where**, and what S2 and S3
> restyle. Layout and tokens: [UI_DESIGN.md](UI_DESIGN.md) §2–§5. Plan:
> [PLAN-phase-8.md](PLAN-phase-8.md).

## Everywhere (the shell, S1: done)

| Feature | Where | Ids |
|---|---|---|
| Robot picker | top bar | `#select-robot-type` |
| Simulate / Hardware switch, device button | top bar | `#btn-sim`, `#btn-hw`, `#btn-device` |
| Enable motors, Calibrate, **STOP** (`Space`) | top bar, every place | `#btn-enable`, `#btn-calibrate`, `#btn-stop` |
| Basic / Advanced, theme, help | top bar | `#btn-view`, `#btn-theme-toggle`, `#btn-help` |
| Places | rail | `#link-editor` (Build), `#nav-simulate`, `#nav-hardware`, `#nav-lab` |
| Mode chip | on the view, top right | `#mode-badge` |
| Fault banner, status bar, toast | under the top bar / bottom / on the view | `#fault-banner`, `#status-bar`, `#toast` |
| Connect wizard, servo dialog, calibration wizard | dialogs, any place | `dialog.cw`, `#calibrate-panel` |

## S2: Build and Simulate

| Feature | Where now | Restyle / to do |
|---|---|---|
| Builder (templates, build list, parts, stats, undo, save, *Try in the simulator*) | Build › Builder tab (`#/build/builder`) | editor cards to Studio (flat, thin borders); *Try* now switches to Simulate in the same tab |
| D-H table, open/save/import/export URDF | Build › Robot tab | *Saved as … Open it in the simulator* links still do a full page load (`/?robot=`): make them in-app like *Try* |
| 3D preview (editor) | Build, beside the builder or the table | its own viewer; follows the theme now |
| Kinematic diagram | Build › Diagram tab | — |
| Hardware setup (boards, wiring, profile, sketch) | Build › Hardware tab (`#/build/hardware`) | S3 may move it into the Hardware place |
| Editor tabs | Build header | could become a sub-nav; the old page header ("Back to the simulator") is gone |
| IK / FK switch, tool target, paths, joint sliders | Simulate panel | `.seg` IK/FK labels wrap at 320 px |
| Joint state | Simulate panel | — |
| Program / Jog / Charts tabs | Simulate panel, below joint state | long; consider collapsible sections |
| View toolbar | on the view, top left (Simulate, Hardware, Lab) | — |
| HUD (TCP, reach, interference, touching pairs, solver time, IK error) | on the view, bottom right (Simulate, Hardware) | latency and IK error moved here from the old top bar |
| Workspace cloud | Jog tab / view toolbar | — |
| URL params `?robot= ?q= ?path= ?t= ?theme=light ?selftest` | all work | the editor writes `?robot=` too (shared by both) |

## S3: Hardware and Lab

| Feature | Where now | Restyle / to do |
|---|---|---|
| Connect wizard entry | Hardware panel (`#hw-connect`) + top bar device button | — |
| Device list (name, link, firmware, channels mapped, faults) | Hardware panel (`#hw-devices`, `src/shell/index.ts`) | basic for now; add link health, control, disconnect |
| Hardware setup v2 | link from Hardware panel to `#/build/hardware` | decide: keep in Build or move |
| Hardware note, *Set zeros*, speed limit | **Simulate** panel (`#hw-motion-note`) | the Enable reason (`#hw-enable-reason`) is invisible on Hardware/Lab; show it there too |
| Telemetry graphs dock | Lab, bottom of the view (`#telemetry-dock`) | Advanced only |
| Tuning panel + motor lab | Lab panel (`#tuning-panel`) | Advanced only; was a floating card, now in flow |
| Calibration wizard entry | Lab panel (`#lab-calibrate`, opens `#btn-calibrate`) | `aria-disabled` outside hardware mode |
| Lab in Basic mode | a card with *Show Advanced tools* (`#lab-show-advanced`) | — |

## Specs

- Changed in S1: `editor-shell.spec.ts` (`/#/build`, `#/build/<tab>` hashes,
  the place scrolls instead of the page, the rail replaces the editor link and
  *Back to the simulator*), `builder.spec.ts` (`/#/build`; *Try in the
  simulator* stays in the tab, Back returns to the builder). New:
  `shell.spec.ts`, `tests/unit/router.test.ts`.
- **To update** (not run in S1): `telemetry-graphs.spec.ts`, `tuning.spec.ts`,
  `calibration.spec.ts` open `/` and expect the dock or tuning panel after
  *Advanced*: they now need `#/lab` (S3). The `/editor.html#…` specs
  (`editor`, `diagram`, `hardware-setup*`) go through the redirect and should
  pass; move them to `/#/build/…` when touched.
- Known, not S1: the tuning panel has two elements with id `tn-fit-title`
  (`ui/tuning/panel.ts`).
