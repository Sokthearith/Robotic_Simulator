# 🎨 UI Design Guide (Workbench)

> **Goal:** a beginner opens the app and moves a robot within 30 seconds,
> without reading anything. Advanced tools appear only when someone asks for
> them.
>
> Status: ✅ **Phase 8 done (2026-12-09); Workbench look (owner's pick, 2026-12-09):** graphite, one orange
> accent, places as top-bar tabs, controls left, readings right. One app with four places
> ([ADR-0031](adr/0031-one-app-shell.md)): the shell, tokens, hints and routes
> are in `frontend/index.html`, `src/styles.css` (which imports `src/styles/`)
> and `src/shell/`; each place has its code and styles in `src/shell/places/`.
> Checked in `shell.spec.ts`, `app.spec.ts`, `editor*.spec.ts` and
> `hardware-place.spec.ts`.
>
> | Where (`frontend/src/`) | What |
> |---|---|
> | `styles.css` | the import list, in cascade order |
> | `styles/tokens.css`, `base.css`, `components.css` | colours and sizes, page defaults, shared components (cards, buttons, controls) |
> | `styles/shell.css`, `safety.css`, `places.css`, `responsive.css` | top bar with the place tabs, context panel, stage and inspector; mode, STOP, Enable, faults, status bar; feature panels in their place; breakpoints |
> | `shell/index.ts`, `router.ts` | switches places; hash routes |
> | `shell/contextPanel.ts`, `motors.ts`, `tooltips.ts`, `quickJump.ts` | the panel and its drawer; the *Motors* block of Hardware and Lab; ⓘ tooltips; the `Ctrl`+`K` quick jump |
> | `shell/places/build.ts`, `simulate.ts` (the inspector), `hardware.ts` (`devices.ts`, `hardwareSetup.ts`), `lab.ts` | each place's own code, next to its `.css` |

---

## 1. Principles

| # | Principle | In practice |
|---|---|---|
| 1 | **Robot first** | The 3D view fills the middle. Panels are slim, flat and can be hidden. |
| 2 | **Simple by default** | A **Basic / Advanced** switch. Basic shows the *Next step* hints; Advanced adds the Lab tools (graphs, tuning, motor lab, calibration). |
| 3 | **Explain as you go** | Robotics words (IK, FK, TCP, encoder…) carry an ⓘ with one plain sentence; [GLOSSARY.md](GLOSSARY.md) has them all. |
| 4 | **Always show the state** | Mode (Simulation or Hardware), connection and faults are always on screen: mode chip, status bar, fault banner. |
| 5 | **Safe by design** | *Enable motors* is an explicit step; **STOP** is in the top bar on every place and on `Space` ([SAFETY.md](SAFETY.md)). |
| 6 | **Calm and precise** | Graphite surfaces, **one** orange accent, thin borders, square corners (3–4 px), no glass, no decoration. Colour marks state, never decorates. |

---

## 2. Layout: one app, four places

```
┌─────────────────────────────────────────────────────────────────────────────────────────┐
│ ▣ Build Simulate Hardware Lab │ Robot [SCARA ▾] (Simulate|Hardware) [Connect] … [Enable] [STOP] │ Adv ☀ ? │ top bar 48 px
├───────────────────┬──────────────────────────────────────────────┬──────────────────────┤
│ Simulate      [⇤] │ [Ortho Iso Front Right Top Fit PNG Drag] ● Simulation │ Joint state   │
│ 💡 Next step: …   │                                              │ Q1 … Q6              │
│ IK / FK           │                  3D VIEW                     │ Program Jog Charts   │
│ Tool target ⓘ     │                                              │                      │
│ Play a path       ├──────────────────────────────────────────────┤ inspector            │
│ context panel     │ TCP ⓘ │ Reach │ Interference │ Solver · IK error │ (Simulate, ≥ 1280 px) │
├───────────────────┴──────────────────────────────────────────────┴──────────────────────┤
│ ● Simulation · No device connected                                          status 26 px │
└─────────────────────────────────────────────────────────────────────────────────────────┘
```

| Place | Route | Middle | Context panel (left) |
|---|---|---|---|
| **Build** | `#/build/<tab>` (`builder`, `robot`, `diagram`, `hardware`) | the robot editor covers the view and scrolls (it has its own 3D preview); its sub-nav of four views stays at the top | none (the editor uses the width) |
| **Simulate** (default) | `#/simulate` | 3D view, view toolbar strip, readout strip | hardware note, then collapsible sections: *Move the robot* (IK/FK switch, tool target or joint sliders), *Play a path* (IK only). *Joint state* and *Program, jog, charts* sit in the **inspector** right of the view from 1280 px (`shell/places/simulate.ts` moves them); narrower, they follow in this panel |
| **Hardware** | `#/hardware`; `#/hardware/setup` | 3D view, view toolbar strip, readout strip; the hardware setup covers the view at `#/hardware/setup` | *Devices* (a card per device, the connect wizard), *Motors* (the steps before *Enable motors*, the hardware note), *Hardware setup* |
| **Lab** | `#/lab` | 3D view, telemetry dock across the bottom | *Motors* (the next step, the hardware note), Calibration entry, tuning panel with the motor lab; the panel is wider here (26 rem, 23 rem below 1440 px) for the charts |

- **Routes** are hash routes (`src/shell/router.ts`): no server change, the
  query (`?robot=`, `?theme=light`, `?q=`, `?selftest`) is kept, Back and
  Forward walk the places, an unknown hash goes to Simulate. The editor's tab
  is the sub-path and changes it in place (no history entry).
- **One 3D view.** It sizes to the middle area and pauses while Build covers
  it. The editor's preview draws only while it is visible.
- **The draft lives as long as the page.** Leaving Build keeps the editor's
  draft in memory; its `beforeunload` guard asks before a reload or a close
  loses unsaved changes. *Try in the simulator* switches to Simulate with the
  draft loaded (same tab, same WebSocket session).
- **`editor.html`** redirects old links: `editor.html?x#diagram` →
  `/?x#/build/diagram`.
- **Ids are stable.** Every element id of the two old pages is kept; feature
  modules and specs find their parts by id. Places are marked with
  `data-places="…"` in `index.html`; the shell hides the rest and writes
  `<html data-place>`.

---

## 3. Colour

Graphite surfaces, one orange accent. Status colours always come **with an icon
or a word**, never colour alone. Tokens live in `src/styles/tokens.css` (`:root`/`.dark`
and `.light`); every module's CSS uses them, so both themes follow.

| Token | Dark (default) | Light | Use |
|---|---|---|---|
| `--bg` | `#101214` | `#E6E8EB` | Behind the view and Build |
| `--surface` | `#1C1F23` | `#FFFFFF` | Top bar, panels, strips on the view |
| `--surface-2` | `#25292E` | `#F2F3F5` | Cards, inputs, buttons |
| `--surface-3` | `#30353C` | `#E3E5E9` | Hover |
| `--border` | `#353941` | `#CFD3D9` | Dividers, panel edges |
| `--border-strong` | `#717986` | `#747B87` | Control outlines (3:1) |
| `--text` | `#E8E9EB` | `#16181B` | Text |
| `--text-muted` | `#A9AEB7` | `#4B5260` | Labels, units, hints |
| `--primary` | `#FF7A1A` | `#A23F00` | The one accent: current place, pressed, focus ring, Simulate |
| `--on-primary` | `#16181B` | `#FFFFFF` | Text on primary |
| `--primary-soft` | primary 16 % on surface | same | Hints, pressed toggles |
| `--live` / `--live-strong` | `#3CCF7E` | `#146C3B` | Hardware mode, connected, OK |
| `--warn` | `#F2B233` | `#8F5200` | Near a limit, clamped, late data |
| `--danger` | `#FF7B72` | `#C62828` | Collision, fault (as text and marks) |
| `--stop` | `#DC2626` | `#DC2626` | STOP and red fills under white text (4.8:1) |

Axis colours in the UI: **X red, Y green, Z blue** (`--axis-x/y/z`, a lighter
set in dark and a darker set in light, so the letters pass AA); the 3D
gizmos keep `#EF4444`, `#22C55E`, `#3B82F6`. The 3D background comes from the viewer's own theme.

**Mode colour:** `--primary` in Simulate, `--live` in Hardware: the mode
switch, the mode chip on the view, the status-bar dot and a thin frame around
the view. All text pairs are AA (4.5:1) on `--bg`, `--surface` and
`--surface-2`; check new tokens before adding them.

---

## 4. Typography

| Role | Font | Size / weight |
|---|---|---|
| UI and body | **IBM Plex Sans** | 14 px / 400–600; 12–13 px in dense panels |
| Place titles | IBM Plex Sans | 17 px / 700 |
| Section titles | IBM Plex Sans | 12 px / 600, uppercase, 0.06 em |
| Numbers | **JetBrains Mono**, `tabular-nums` | 13 px / 500, so digits don't jump |

Fonts come from npm (offline), never a CDN. Text is never smaller than 12 px.

---

## 5. Components

| Component | Behaviour |
|---|---|
| **Top bar** | 48 px. Logo (the name shows from 1800 px; below it is the page's `h1` for screen readers) · the four places as tabs · robot picker · `Simulate | Hardware` · device button · *Enable motors* · *Calibrate* · **STOP** · Advanced · theme · help. Words drop before controls do (§8). |
| **Place tabs** | Four links in the top bar (icon + word; the icons hide below 1600 px), keyboard reachable; the current place has `aria-current="page"` and a 2 px primary underline. |
| **Context panel** | On the left, 320 px (300 px below 1440). A title per place and a *Hide the panel* button; hidden, a *Show panel* button sits on the view. Below 1024 px it is a drawer over the view from the left, closed at start, `Esc` closes it. |
| **Quick jump** | `Ctrl`+`K` or the search button in the top bar (its words show from 1800 px): a dialog with one searchable list of the places and their pages, the other robots, and common actions (connect a device, mode, Basic/Advanced, theme, help). Arrows and `Enter`; `Esc` closes. It navigates or presses the page's own buttons, so their rules still apply (`shell/quickJump.ts`). |
| **Joint state** | A table, one row per joint: number, a bar with a mark where the joint sits between its limits, the value. |
| **Inspector** | Simulate only, right of the view, 280 px (256 px below 1440), from 1280 px wide: *Joint state* and *Program, jog, charts*. Empty and gone on narrower windows. |
| **Strips on the view** | The view toolbar is a strip along the top of the view with the mode chip at its right end; the readouts (TCP, reach, interference, solver, IK error) are a strip along the bottom, one cell per value, label over number. Toasts float above the readout strip. |
| **Next step hint** | One sentence per place with a lightbulb, at the top of its panel (Build: in its header). Shown in Basic, hidden in Advanced. |
| **ⓘ tooltip** | `.term` + `.term-tip` button + `role="tooltip"` text (`aria-describedby`). Shows on hover after 400 ms and at once on keyboard focus; `Esc` hides it; max 280 px. |
| **Help** | The `?` button opens a native popover: the four places in one line each, the keys, where the glossary is. |
| **Buttons** | `.btn` (36 px; `.btn-44` for primary actions), `.btn-primary`, `.seg` for segmented and toggle buttons (`aria-pressed` / `aria-selected`), `.tb-btn` in the top bar. A button that can't be used now is `aria-disabled`, stays focusable and says why. |
| **Cards** | `.card`: surface-2, thin border, 4 px radius. Never nested. Messages and problems (editor) are a light tint and outline of their state's colour with an icon and words; no thick coloured edge. |
| **Build sub-nav** | The editor's views (Builder, Robot, Diagram, Hardware) as WAI-ARIA tabs drawn as an underlined bar, 44 px, sticky at the top of the Build place; the current one has a 2 px primary line and `aria-selected`. Arrows, Home and End move between them; the route follows (`#/build/<tab>`). *Saved as … Open it in the simulator* and *Try in the simulator* switch to Simulate in the same page (`data-open-robot`, `editor/mount.ts`). |
| **Collapsible section** | Simulate's panel: native `<details>` with a 40 px summary (icon, uppercase title, a one-line summary that stays visible when closed, a chevron). Beginners start with *Move the robot*, *Play a path* and *Joint state* open and the tools closed; each section's open state is remembered (`localStorage` `robosim.simulate.sections`). Sliders sit in one flat card with a line between rows. |
| **Mode switch** | Switching to Hardware opens the connect wizard if no device is connected. |
| **Connect wizard** | 4 steps: ① port or network → ② identify → ③ map joints → ④ test and enable. It shows what the device says it can do (its `CAPABILITIES`), never what a board name suggests; errors in plain words with the code in the details. |
| **Enable motors** | Next to STOP, 44 px. Outlined green off, filled green on. `aria-disabled` with the reason in words while it can't be pressed (fault, another tab, a joint not zeroed: *Set zeros in the connect wizard*): a warning icon on the button, and the reason under it on hover and focus (`#btn-enable-tip`, visual; screen readers get `#hw-enable-reason`). In hardware mode while it isn't offered at all (joints not mapped), the top bar shows **Motors not ready** with the next step in its name, a link to Hardware (`#tb-motors-why`). Every STOP, fault, reconnect or mode change turns the motors off. |
| **Steps before Enable** | Hardware › *Motors*: a checklist in words (`ui/readiness.ts`, the same state as Enable): device connected, Hardware mode, joints mapped, this tab controls the device, no faults, zeros set. Each has an icon **and** a word for screen readers (done, to do, later); a step that is ours to do has its button (*Connect a device*, *Switch to Hardware*, *Map joints*). The headline says *Motors off · N steps…*, *Ready: press Enable motors* or *Motors on · speed N %*. Lab shows the headline and the next step, with *See all steps*. It adds no rule: SAFETY.md is unchanged. |
| **Hardware note, speed limit** | One element (`#hw-motion-note`), in hardware mode: why Enable can't be pressed, *Set zeros in the connect wizard*, and with motors on the 5–100 % speed slider (starts at 25 %). It moves into the panel of the place shown (Simulate, Hardware, Lab), so the reason is visible wherever Enable is; Simulate adds why the sliders are locked, solid = measured, see-through = commanded. |
| **Device card** | Hardware › *Devices*, one per device, as it describes itself: name and a state badge (dot **and** word: Connected, Link slow / lost, N faults), connected by, firmware, channels and how many are mapped, link (good / slow / lost, round trip, telemetry rate), who controls it, faults. *Disconnect* (the device stops its motors first). No device: a dashed empty state and *Connect a device* (primary). |
| **Hardware setup** | `#/hardware/setup` covers the view like Build, with *Back to the robot view*; the panel stays. One mount (`#editor-hardware`), shared with Build's Hardware tab (`#/build/hardware`): the element moves to the place that shows it, so its draft and ids stay one. The wiring diagram is a light sheet in both themes (its wire colours are made for it, and *Download SVG* saves the same). |
| **Toast** | Bottom right of the view, 4–5 s, for non-blocking news and refusals in plain words. |
| **Fault banner** | Full width under the top bar, red, on every place, until cleared; plain words with the code in small print and *Clear fault*. |
| **Status bar** | Mode, device and who controls it, link, telemetry rate, motors, faults, "✓ calibrated". |
| **Empty states** | Say what is missing and offer the next action ("No device connected. Switch to Hardware…"). |

Icons: **Lucide** from npm, 18 px (16 px in the place tabs). Icon-only buttons have
an `aria-label` and a tooltip. No emoji or Unicode glyphs as UI icons (the
docs may use emoji).

---

## 6. 3D view and hardware mode

- **Camera:** orbit, pan, zoom; the view toolbar (top left) has orthographic,
  Iso/Front/Right/Top, *Fit* (`F`), PNG and the target gizmo.
- **Robot:** colours from the robot file; collision parts glow `--danger`.
  The IK target is a draggable sphere.
- **Ghost robot** (hardware mode, motors on): translucent, the commanded pose
  (`state.q_cmd`); the solid robot is the measured pose. Hidden when the
  motors are off. Tests read it through `window.__viewer`.
- **STOP rules** ([SAFETY.md](SAFETY.md)): STOP is in the top bar on **every
  place**, red (`--stop`), 44 px, never disabled while a device is
  connected, and `Space` is STOP wherever focus is (text fields excepted).
  It shows whenever a device is connected, in either mode. The wizard and
  the calibration dialog carry their own STOP too.
- **Hardware mode** adds *Enable motors* and *Calibrate* to the top bar, a
  green frame around the view and the mode chip in green. Hardware control is
  desktop only.

## 7. Telemetry graphs (Lab · Advanced · Phase 5)

✅ Built in P5-T7 (`frontend/src/ui/graphs/`), checked with axe in both themes
in `frontend/tests/e2e/telemetry-graphs.spec.ts`.

- ✅ **Basic / Advanced switch:** the **Advanced** button in the top bar, next
  to the theme button (§5). Basic is the default; the
  choice is remembered (`localStorage` `robosim.ui.advanced`) and mirrored on
  `<html data-view="basic|advanced">`. The dock (and the tuning panel, P5-T8)
  show only in Advanced (`ui/viewMode.ts`, which both subscribe to).
- ✅ **The dock:** across the bottom of the 3D view in the **Lab** place, flush
  with its edges (a docked strip with a top border, not a floating card). It starts
  collapsed: a **Telemetry graphs** header button (`aria-expanded`) and a
  one-line summary (live, paused, waiting). Open, it is resizable: drag its top
  edge, or focus the handle (`role="separator"`) and use ↑ ↓ (Shift for bigger
  steps, Home / End).
- ✅ **Charts:** library **uPlot** (canvas, from npm). One card per joint ticked
  under *Joints* (default: the first mapped joint), with a 10 s window on the
  device clock: target **dashed** and position **solid** in the main chart,
  the error in its own small chart below. *More signals* adds velocity,
  current and controller output, each in its own small chart. Every signal has
  its own colour **and** dash style (target amber dashed, position primary
  solid, error red dotted, velocity green dash-dot, current blue long-dash,
  output grey dash-dot-dot), and the legend swatches draw the same.
- ✅ **Only what the device streams** (`hw.device` `telemetry`): without `err`
  there is no target line and no error chart, and the dock says so; `cur` is
  offered only when listed. Values arrive on the channel side and are turned
  into joint values with the session mapping exactly as the backend does
  (`joint = actuator / (direction × gear_ratio) − zero_offset`; velocity and
  error divided by `direction × gear_ratio` only; target = position + error).
- ✅ **Values as text** beside the legend, in the joint's display unit (° or mm,
  as the rest of the UI writes them): the latest sample, or the one under the
  pointer ("at 12.34 s"), so values are accessible without the chart.
- ✅ **Pause / Resume** (button or `P`; `P` is ignored while typing in a text
  field or inside a dialog): the charts and values freeze and stay readable;
  data keeps arriving underneath. Hovering a chart shows the exact values at
  that instant ("at 12.34 s"); keyboard focus on a chart has no cursor of its
  own, so from the keyboard the values text gives the exact latest (or, when
  paused, frozen) values. **Zoom:** drag across a chart (time only), or
  **Zoom in** from the keyboard (the newest half); zooming pauses. **Reset
  zoom** goes back to the 10 s window; **Resume** follows live again.
- ✅ **Export CSV** of what is visible (the zoomed span, if zoomed), made in the
  browser: the ADR-0012 columns `t,joint,channel,pos,vel,cur,err,out,target`,
  SI units on the joint side, empty cells for fields not streamed, after a short
  `#` header (window, devices, mapping, units). The dock says how many rows it
  wrote. It holds what the browser received (≤ 100 frames/s per device); full
  rate recordings come from the backend (`GET /api/recordings/{id}.csv`).
- ✅ **Empty states**, each with its next action: no device → *Connect a
  device* (opens the connect wizard); connected but nothing mapped → *Open the
  connect wizard*; nothing ticked → "Tick a joint above"; a device that streams
  nothing says so. Simulated joints have no telemetry, so the dock offers none.
- ✅ **Keyboard:** every control is in the Tab order (handle, header, joint and
  signal boxes, Pause, Zoom in, Reset zoom, Export CSV, the scrolling chart
  area). While a device is connected `Space` is STOP, so **Enter** ticks a box.
- ✅ **Speed:** redraws are throttled to animation frames; the median chart
  update (`setData` with uPlot's draw) is well under 8 ms, measured in the e2e
  test through `window.__robosimGraphStats`.

---

## 7a. Tuning panel (Lab · Advanced · Phase 5)

✅ Built in P5-T8 (`frontend/src/ui/tuning/`), checked with axe in both themes
in `frontend/tests/e2e/tuning.spec.ts`. What it sends (`hw.gains`, `hw.step`,
`hw.record.*`, `analysis.sysid`) is answered by the backend's tuning API
(P5-T6, [WEBSOCKET_API.md §5](WEBSOCKET_API.md#control-and-analysis--phase-5));
a backend without it answers `NOT_AVAILABLE`, which the panel puts in plain
words ("This version of the backend can't do that yet").

- **Where:** in the **Lab** place's context panel, under *Calibration*, as a
  section of the panel (no card of its own). Advanced mode only, collapsed by
  default: a **Tuning** header button (`aria-expanded`, styled like the other
  section titles) and a one-line summary.
- **One joint at a time**, chosen from the mapped joints (the device and
  channel are written under it). Empty states, each with its next action: no
  device → *Connect a device*; nothing mapped → *Open the connect wizard*.
- **PID gains:** one field per name in the channel's `gains` capability, in
  its order; the panel names no gain itself. Without `pid_tuning` (or a
  channel that lists no gains) the fields are replaced by a plain sentence.
  Values are checked before sending (a number, 0 or more; an empty field keeps
  its value). **Apply** sends `hw.gains`; *Last applied* shows the reply. A
  `CONFIRM_NEEDED` answer opens a dialog naming each held-back gain, from its
  old value to the new one ("from unknown, the board's default" when the
  backend never sent it); **Cancel** has the focus, **Send anyway** resends
  with `confirm`, and only if the joint is still on the channel the backend
  checked, on the same connection, and still selected (the dialog closes,
  sending nothing and saying why, when the joint's device or channel goes away
  or changes, or the connection to the backend drops). After a second change, **Restore previous
  gains** puts back, in one click, the values from before the last change
  (with *Before the last change: …* under it); once restored it is gone, so it
  never offers the bad values back. A gain first sent in that change had a
  value this tab didn't know, so it stays and the note says so. Neither the
  backend nor the board reports default gains, so the panel can't offer
  "factory defaults": send the defaults once, and later changes can be undone.
- **Gains belong to a channel and a connection.** *Last applied*, the filled
  fields and *Restore* are kept per device channel, and forgotten when that
  device disconnects, the channel is unmapped, or the page reconnects to the
  backend: the backend forgets what it sent, and a real board usually
  reboots. **Enable motors** forgets them too: each enable sends the robot
  profile's settings again (`CONFIGURE_JOINT`), PID values included when the
  profile has some, and the panel says so. A new board starts with empty
  fields ("unchanged"), so Apply sends only what you typed. A late `hw.gains`
  reply for a channel that has gone is ignored.
- **Step test:** a step size in the joint's display unit (degrees or mm, at
  most 5, like a jog), then **Run step**. The chart shows the commanded ramp
  (amber, dashed) and the position (primary, solid); the metrics are written
  in words: "Overshoot 12 % (the joint went 0.6° past the target)", rise time,
  settling time ("didn't settle" when it never did), steady-state and
  tracking error.
- **Recordings:** **Record** (an optional length, else 60 s) and **Stop**;
  the list holds what this tab saw (`hw.recording`, including a recording
  that stopped by itself, and each step test's), newest first, each with
  **Download CSV** (`/api/recordings/{id}.csv`; a link anywhere else is not
  offered).
- **Fit a model:** the position model (DC motor) or the speed model (first
  order + dead time), a finished recording, **Fit**. The parameters are listed
  with their units, in the joint's display unit like the chart (`°/s per 1`,
  not `rad/s per 1`), R² in words ("explains 97 % of how the joint moved"), a
  warning below R² 0.8, and the model's curve (dashed) over the data.
- **Can't be used now?** A button that can't be used (motors off, another tab
  controls the device, nothing recorded yet) stays focusable,
  `aria-disabled`, and says why under it, like *Enable motors*.
- **Keyboard:** every control is a native button, field, list or link in the
  Tab order; **Enter** presses a button (`Space` is STOP while a device is
  connected).

## 7b. Motor lab, calibration and servos (Lab · Advanced · Phase 7 area G)

🟡 Built in Phase 7 area G (`frontend/src/ui/calibrate/`, `ui/tuning/lab.ts`,
`ui/calibrated.ts`, `app/bench.ts`, `app/servos.ts`), checked with axe in
`frontend/tests/e2e/calibration.spec.ts`. The words and checks are DOM-free
and unit-tested (`tests/unit/areaG.test.ts`). The bench tests on real motors
(HT-34, HT-36…HT-38) are still to do.

- **Servo dialog** (SAFETY.md rule 12, ADR-0026). Before **every** *Enable
  motors* of a robot with RC servos (top bar, the connect wizard's step ④,
  the calibration wizard), a dialog names each servo joint and the park angle
  it will jump to, in the joint's display unit, explains in one line what an
  RC servo is (ⓘ), and asks to keep hands away and STOP within reach.
  **Cancel** has the focus and sends nothing more; **Turn the motors on**
  sends `hw.enable` again with exactly the angles shown (`confirm_servos`).
  A STOP, a lost device or a lost connection closes it, sending nothing. The
  answer is never remembered.
- **Bench confirmation** (SAFETY.md rule 11, ADR-0029). Anything that moves a
  motor by itself (calibration moves, auto-tune, test patterns) first asks for
  two ticked boxes: *the motors are on the bench* and *the E-stop is within
  reach* (`hw.bench.confirm`). The bench rule is written in plain words where
  it applies: "every test move goes at most 15° (or 15 mm) from where it
  starts, at no more than 25 % of the joint's top speed". When the backend
  clears the confirmation (reconnect, fault, new robot) the wizard goes back
  to step 1 and says why.
- **Calibrate** (top bar, hardware mode) opens a wizard with 8 steps and a
  progress bar, for one mapped joint at a time (a joint picker in the header,
  with "✓ calibrated" next to the ones that are): ① Safety → ② Wiring (motors
  off, turn the joint by hand; live ticks per encoder) → ③ Direction (a test
  move, then "which way did it turn?") → ④ Gear ratio (with the joint encoder,
  or a protractor: move ≤ 15°, then type what you read) → ⑤ Zero (absolute
  encoders only) → ⑥ Travel limits (motors off, mark each end by hand; the
  live position is shown) → ⑦ Auto-tune (≤ 6 step tests, each run listed;
  *Keep* or *Discard*; a gain over 10× its start asks first) → ⑧ Save (a
  summary of what will be written, an optional profile name, **Save to
  profile**; a note when a fix needs the sketch regenerated). Every step runs
  with the motors off (the backend drives the one joint by itself) and shows
  the motors' state, with *Turn motors off* when they are on,
  what it measured and what it will save, in words. Steps can be skipped.
  **STOP** sits in the wizard's header and `Space` works throughout; closing
  the wizard during a move stops it. Robotics words have an ⓘ that opens a
  one-line explanation (encoder, gear ratio, absolute encoder, travel limits,
  gains, step test, hardware profile, E-stop).
- **"✓ calibrated"** in the status bar (hardware mode) lists the joints the
  last `hw.calib.save` wrote a `calibrated` block for; a new robot clears it.
- **Motor lab** (a section of the tuning panel, §7a): the bench confirmation
  inline; **Test pattern** (back and forth, sine or triangle; amplitude ≤ 15°
  or 15 mm, seconds per cycle ≤ 60, cycles; *Start* / *Stop pattern*; the
  state in words); **Encoder compare** on a recording of a joint with a second
  encoder: backlash, drift and the gear check in words (a warning icon when
  worth a look) and Δ = motor − joint over time; **Telemetry rate**: a box to
  let the backend pick the fastest rate that keeps the link ≤ 50 % busy, with
  the rate, the load and dropped frames in words.
- **Step test, Phase 7 additions** (§7a): IAE among the metrics, the backend's
  hints in plain words, the IAE change since the run before, and the last 5
  runs' positions overlaid (muted, each its own dash, named by their gains).
- **Gains** (§7a): **Read from the board** (`hw.gains.read`, when the board
  lists `get_gains`) fills the fields without sending anything; **Save to
  profile** (`hw.gains.save`) writes the applied gains and says where.
- **Telemetry graphs** (§7): a **Window** choice of 2, 5, 10, 20, 30 or 60 s.

---

## 8. Responsive and motion

| Width | What changes |
|---|---|
| ≥ 1800 px | The app name and the quick jump's words show in the top bar. |
| ≥ 1600 px | Every label shows: the logo, the place tabs' icons, *Robot*, *Calibrate*, *Advanced*, the mode switch's icons; robot picker up to 13 rem, device button up to 12 rem. |
| below 1600 px (1440, 1280) | Those labels and icons hide (the controls keep their names), the picker and device button narrow (8.5 rem, 7 rem); the panel is 320 px and the inspector 280 px at 1440, 300 px and 256 px below. Hardware mode with Enable, Calibrate and STOP fits without a horizontal scroll at 1280 and 1440 (checked in `shell.spec.ts`). |
| < 1024 px | The context panel becomes a drawer over the view, closed at start. |
| < 768 px | View and joint sliders only (teaching on tablets); not built yet. |

Transitions are 150–200 ms `ease-out`; nothing bounces. The robot's motion
is never animated by the UI. With `prefers-reduced-motion`, transitions are
off.

---

## 9. Accessibility

- [x] AA contrast in both themes (text 4.5:1, control outlines 3:1); axe finds
  nothing on any place in dark and light (`shell.spec.ts`).
- [x] Every control is keyboard reachable with a visible 2 px `--primary`
  focus ring; the place tabs use `aria-current`, tabs use WAI-ARIA tabs.
- [x] Icon-only buttons have `aria-label`; status is never colour alone.
- [x] Tooltips show on focus and hide on `Esc`.
- [x] Faults use `role="alert"`, toasts and the readout strip `aria-live="polite"`.
- [x] Targets: 32 px in dense panels, 44 px for STOP, Enable and primary
  actions.
- [x] The theme choice is remembered (`localStorage` `robosim.ui.theme`,
  `src/ui/theme.ts`, applied before the app talks to the backend); `?theme=light`
  or `?theme=dark` wins for that page load. Dark is the default;
  `prefers-color-scheme` is not read (3D reads better on dark).

## 10. Keyboard

| Key | Action |
|---|---|
| `Space` | **STOP** while a device is connected (any place, any focus but a text field) |
| `F` | Frame the robot |
| `P` | Pause / resume the telemetry graphs |
| `Ctrl+Z` / `Ctrl+Y` | Undo / redo in the builder (only while Build is shown) |
| `Esc` | Close a dialog, the help popover, the panel drawer, a tooltip |

## 11. First run

The default place is Simulate with a robot loaded, so the first thing a
beginner sees is a robot they can drag. The *Next step* hint in each place
says what to do there. A welcome card and a short tour are 🔮 future.
