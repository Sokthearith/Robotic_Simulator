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

✅ Done 2026-12-09 (S2). Ids unchanged; specs moved to `/#/build/…`.

| Feature | Where now | Restyle / to do |
|---|---|---|
| Builder (templates, build list, parts, stats, undo, save, *Try in the simulator*) | Build › Builder tab (`#/build/builder`) | ✅ Studio cards (flat, thin borders, 10 px), messages with an icon and words; *Try* switches to Simulate in the same tab |
| D-H table, open/save/import/export URDF | Build › Robot tab | ✅ *Saved as … Open it in the simulator* (table and builder) switches to Simulate in the same page (`data-open-robot`); a modified click still opens a new tab |
| 3D preview (editor) | Build, beside the builder or the table | its own viewer; follows the theme |
| Kinematic diagram | Build › Diagram tab | — |
| Hardware setup (boards, wiring, profile, sketch) | Build › Hardware tab (`#/build/hardware`) | S3's |
| Editor tabs | Build, under the header | ✅ a sub-nav: underlined tab bar, 44 px, sticky at the top of the place (`src/shell/places/build.css`) |
| IK / FK switch, tool target, paths, joint sliders | Simulate › *Move the robot*, *Play a path* | ✅ IK/FK words on one line at 320 px (icons drop below 1440 px); sliders in one flat card; paths show with IK only |
| Joint state | Simulate › *Joint state* | ✅ two columns, label and value |
| Program / Jog / Charts tabs | Simulate › *Program, jog, charts* | ✅ collapsible sections (`<details>`, open state remembered, `src/ui/sim/sections.ts`); the tools start closed |
| View toolbar | on the view, top left (Simulate, Hardware, Lab) | ✅ one quiet bar: flat buttons, toggles in primary-soft |
| HUD (TCP, reach, interference, touching pairs, solver time, IK error) | on the view, bottom right (Simulate, Hardware) | — |
| Workspace cloud | Jog tab / view toolbar | — |
| URL params `?robot= ?q= ?path= ?t= ?theme= ?selftest` | all work | ✅ the theme choice is remembered (`src/ui/theme.ts`); `?theme=` wins |

## S3: Hardware and Lab

✅ Done 2026-12-09 (S3). Ids unchanged; new: `#tb-motors-why`, `#btn-enable-tip`,
`#hw-ready-*`, `#lab-ready-*`, `#hw-dev-*`, `#place-hw-setup`. Code:
`src/shell/hardwarePlace.ts`, `src/ui/readiness.ts`, `src/shell/places/{hardware,lab}.css`.

| Feature | Where now | Restyle / to do |
|---|---|---|
| Connect wizard entry | Hardware › *Devices* (`#hw-connect`, primary *Connect a device* with no device) + top bar device button | ✅ |
| Device list | Hardware › *Devices* (`#hw-devices`) | ✅ a card per device: state badge (dot + word), connected by, firmware, channels mapped, link health and round trip, telemetry rate, who controls it, faults, *Disconnect* |
| Hardware setup v2 | Hardware › `#/hardware/setup` (covers the view, *Back to the robot view*); still Build's Hardware tab too | ✅ one mount (`#editor-hardware`) that moves to the place showing it; the wiring sheet stays light in both themes |
| Hardware note, *Set zeros*, speed limit | `#hw-motion-note` moves into Simulate, Hardware › *Motors* or Lab › *Motors* | ✅ the Enable reason shows on all three; the top bar shows it under Enable (hover, focus) and *Motors not ready* while Enable isn't offered |
| Steps before Enable | Hardware › *Motors* (checklist), Lab › *Motors* (the next step) | ✅ new (`ui/readiness.ts`, unit-tested); no new rule |
| Telemetry graphs dock | Lab, across the bottom of the view (`#telemetry-dock`) | ✅ docked strip, Advanced only |
| Tuning panel + motor lab | Lab panel (`#tuning-panel`) | ✅ a section of the panel, no card; the Lab panel is wider (26 rem); duplicate id `tn-fit-title` fixed (`tn-fit-result-title`) |
| Calibration wizard entry | Lab panel (`#lab-calibrate`, opens `#btn-calibrate`) | `aria-disabled` outside hardware mode |
| Lab in Basic mode | a card with *Show Advanced tools* (`#lab-show-advanced`); *Motors* shows in Basic too | — |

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
- Changed in S3: `telemetry-graphs.spec.ts`, `tuning.spec.ts` (open `#/lab`),
  `calibration.spec.ts` (goes to Lab before the motor lab), `hardware-setup*.spec.ts`
  (`/#/hardware/setup`), `shell.spec.ts` (*Open the hardware setup* goes to
  `#/hardware/setup`). New: `hardware-place.spec.ts`, `tests/unit/readiness.test.ts`.
- Fixed in S3: the tuning panel's duplicate id `tn-fit-title`.
