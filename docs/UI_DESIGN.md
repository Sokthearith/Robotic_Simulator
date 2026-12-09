# 🎨 UI Design Guide

> **Goal:** a beginner should open the app and move a robot within 30 seconds,
> without reading anything. Advanced tools appear only when someone asks for
> them.
>
> Status: 🟡 **partly applied**. Phase 1.5 Step 1 applied the colour tokens,
> fonts, Lucide icons, focus ring and reduced-motion rule to the ported v4
> layout. Phase 2 added the hardware parts: the `Simulate | Hardware` mode
> switch, the connect wizard, the **STOP**
> button with `Space`, the fault banner, the status bar and the mode colour.
> They are checked with axe in `frontend/tests/e2e/hardware.spec.ts`. Phase 3
> (P3-T9) added ✅ **Enable motors**, the ✅ **speed limit**, the ✅ **ghost
> robot**, refusals in plain words and the motors and stale-telemetry state in
> the status bar (axe-checked in `frontend/tests/e2e/hardware-motion.spec.ts`).
> P3-T10 built ✅ wizard step ④ *Test & enable*: jog ±5°, flip direction,
> *Set zero here* and *Enable motors* (axe-checked in `wizard-jog.spec.ts`).
> P4-T9 added ✅ **Network (Wi-Fi)** to step ①, with the network notice and
> recent addresses (axe-checked in `network-connect.spec.ts`), and made the
> wizard follow the device's capabilities: channels in plain words, unusable
> channels marked, no *Set zero here* on a board without it
> (axe-checked in `capabilities.spec.ts`).
> The rest of the layout in §2 and the other components in §5 come in later
> phases.

---

## 1. Design principles

| # | Principle | What it means in practice |
|---|---|---|
| 1 | **Robot first** | The 3D view takes most of the screen. Panels are slim and collapsible. |
| 2 | **Simple by default, powerful on demand** | A **Basic / Advanced** switch. Basic shows joints, IK target and play paths. Advanced adds frames, collision details, telemetry and PID. |
| 3 | **Explain as you go** | Every robotics term (FK, IK, TCP, encoder) has an ⓘ tooltip in plain language plus a "Learn more" link to the [glossary](GLOSSARY.md). |
| 4 | **Always show the state** | The user always knows: which mode (Simulate or Hardware), whether hardware is connected, and whether anything is wrong. |
| 5 | **Safe by design** | Hardware actions need an explicit *Enable motors* step. **STOP** is always visible and reachable from the keyboard (`Space`) in hardware mode. |
| 6 | **Same look, two sources** | Simulation and hardware share one layout. Only the mode colour and the data source change. |

---

## 2. Layout

```
┌───────────────────────────────────────────────────────────────────────────────┐
│ ◆ Robotic Simulator  │ Robot: [Mini SCARA ▾] │ ( Simulate | Hardware ) │ ☀/☾ ? │  ← top bar (56px)
├──────────────┬────────────────────────────────────────────────┬───────────────┤
│ JOINTS       │                                                │ IK TARGET     │
│ Q1  ━━━●━━━  │                                                │ X  0.260 m    │
│ Q2  ━━●━━━━  │               3D VIEWPORT                      │ Y  0.150 m    │
│ Q3  ━━━━●━━  │        (orbit · pan · zoom · drag target)      │ Z  0.300 m    │
│ [Home]       │                                                │ [Solve] ✓ ok  │
│              │  ┌ HUD ───────────┐                            │               │
│ PATHS        │  │ TCP 0.26 0.15… │                            │ ROBOT INFO    │
│ ○ Circle     │  │ ✓ No collision │                            │ 3 joints      │
│ ○ Box        │  └────────────────┘                            │ reach 0.65 m  │
│ [▶ Play]     │                                                │               │
├──────────────┴────────────────────────────────────────────────┴───────────────┤
│ ▸ Telemetry (Advanced)          collapsed by default                          │  ← bottom dock
├───────────────────────────────────────────────────────────────────────────────┤
│ ● Simulation · 60 fps · solver 2.1 ms                              v0.1.0     │  ← status bar (28px)
└───────────────────────────────────────────────────────────────────────────────┘
```

- **Left panel (280px):** *what to move*: joints, home, paths.
- **Right panel (300px):** *where to go and details*: IK target, robot info,
  and in hardware mode the device panel.
- **Bottom dock:** telemetry graphs. Hidden in Basic mode, and resizable.
- **Below 1024px:** the panels become slide-over drawers and the viewport stays
  full width. **Below 768px:** view-only and joint sliders (teaching on
  tablets). Hardware control is desktop-only.

### Hardware mode additions

```
top bar:  … ( Simulate | ● Hardware )  [ ⏻ Enable motors ]  [ ■ STOP ]  ← red, always visible
right:    DEVICE  ESP32-StepperPCB · fw 0.3.1 · /dev/ttyUSB0 · ● connected
          Channel map:  Q1 → ch0 ✓   Q2 → ch1 ✓   Q3 → — (unmapped)
viewport: solid robot = measured position · ghost robot = commanded target
status:   ● Hardware · Motors on · speed 25 % · link 4 ms · telemetry 100 Hz · 0 faults
          (+ "Position data is late" when the telemetry is stale)
```

Until the top bar is reorganised (§2), hardware mode below 1536px wide (and
Simulate mode while a device is connected, since STOP shows then too) makes
room for *Enable motors* and STOP by hiding the title's subtitle, the theme
button's text (it keeps its `aria-label` and tooltip) and the latency and IK
error readouts (`.hw-compact` in `styles.css`). Below 1440px the subtitle, the
theme text and the latency readout hide in every mode (`.narrow-compact`), and
the robot picker is capped in width with the full name as its tooltip.

---

## 3. Colour

The base is **slate** (calm and technical) with an **indigo** primary (friendly
and educational). Status colours always come **with an icon and text**, never
colour alone.

### Tokens (dark theme is the default, since 3D scenes read better on dark)

| Token | Dark | Light | Use |
|---|---|---|---|
| `--bg` | `#0B1120` | `#F8FAFC` | App background |
| `--surface` | `#111827` | `#FFFFFF` | Panels, cards |
| `--surface-2` | `#1E293B` | `#F1F5F9` | Inputs, hovered rows |
| `--border` | `#334155` | `#CBD5E1` | Dividers |
| `--text` | `#F1F5F9` | `#0F172A` | Body text |
| `--text-muted` | `#94A3B8` | `#475569` | Labels, units |
| `--primary` | `#818CF8` | `#4F46E5` | Buttons, focus ring, simulation mode |
| `--on-primary` | `#0B1120` | `#FFFFFF` | Text on primary |
| `--live` | `#22C55E` | `#16A34A` | Hardware connected, OK |
| `--warn` | `#F59E0B` | `#B45309` | Near a joint limit, clamped IK target |
| `--danger` | `#EF4444` | `#DC2626` | Collision, fault, STOP button |
| `--viewport-bg` | `#0B1120` → `#111827` gradient | `#E2E8F0` → `#F8FAFC` | 3D background |

**3D axis colours** follow the robotics convention everywhere (frames,
gizmos, graphs): **X red `#EF4444`, Y green `#22C55E`, Z blue `#3B82F6`.**

**Mode colour:** the mode switch, status bar dot and viewport border tint use
`--primary` in Simulate and `--live` in Hardware. You can tell the mode at a
glance.

All text and background pairs meet **WCAG AA (4.5:1)**. Check new tokens with
a contrast checker before adding them.

---

## 4. Typography

| Role | Font | Size / weight |
|---|---|---|
| UI and body | **Plus Jakarta Sans** | 14px / 400–500 (panels), 16px for docs and dialogs |
| Headings and panel titles | Plus Jakarta Sans | 12px / 600, uppercase, letter-spacing 0.06em |
| Numbers (joint values, TCP, telemetry) | **JetBrains Mono** with `font-variant-numeric: tabular-nums` | 13px / 500, so digits don't jump while values change |

Fonts are installed from npm (`@fontsource-variable/plus-jakarta-sans`,
`@fontsource-variable/jetbrains-mono`), **not** from a CDN, so the app works
offline. Text is never smaller than 12px.

---

## 5. Components

| Component | Behaviour |
|---|---|
| **Joint slider** | Label + ⓘ, slider, numeric input, unit (`°`/`mm`). Turns `--warn` within 5% of a limit and shows limit ticks. Arrow keys step by 1°/1 mm, and `Shift`+arrow by 10. Double-click resets the joint to home. |
| **Mode switch** | A segmented control: `Simulate | Hardware`. Switching to Hardware opens the **Connect wizard** if no device is connected. |
| **Connect wizard** | 4 steps with a progress bar: ① choose port (with *Refresh* and a plain-language "Don't see your board?" help), or **Network (Wi-Fi)**: an address and a port (default 5757) with *Recent* addresses → ② identify (`HELLO`, showing the board name, firmware and channels, and what each channel can do in plain words) → ③ map joints to channels (dropdowns, pre-filled from the robot file) → ④ test each channel with a small jog, then **Enable**. See *The wizard follows the device* below. |
| **STOP button** | Red, top right, 44px tall, label "STOP" with an icon, keyboard `Space`. Never disabled while hardware is connected. |
| **Enable motors** ✅ | Next to STOP, 44px, with a power icon. Shown only in hardware mode once a device is connected and every moving joint is mapped. Outlined green when the motors are off ("Enable motors"), filled green when on ("Disable motors"). While a fault is latched, another tab controls the device, or a joint isn't zeroed yet (SAFETY.md rule 8: "Set zero on every joint first (1 of 3 done)", with a **Set zeros in the connect wizard** button that opens step ④), it is `aria-disabled`, stays focusable, and says why in plain words under the hardware note and in a toast when pressed. Every STOP, fault, clear, reconnect or mode change turns the motors off, so it must be pressed again. |
| **Speed limit** ✅ | In the hardware note of the left panel, only while the motors are on: a 5–100 % slider (`hw.speed` on release) with the value as text. "First moves are slow (25 %) for safety"; every enable starts at 25 % again. |
| **Hardware note** ✅ | Top of the left panel in hardware mode. Motors off: why the joint sliders are locked and IK only checks reach. Motors on: solid = measured, see-through = commanded, STOP / `Space`. Demo paths stay locked on hardware (no path streaming yet). |
| **HUD (viewport overlay)** | TCP position, collision status (✓ or ✗ with the pair name), solver time. Semi-transparent surface, so it never hides the robot centre. |
| **Toast** | Bottom-right, 4 s, for non-blocking info such as "Target was outside reach: moved to the nearest point". Refused moves on hardware use it too: "Refused: the arm would hit the floor (upper_arm and floor). Nothing was sent to the robot." |
| **Fault banner** | A full-width red bar under the top bar for hardware faults. It stays until acknowledged, has a *Clear fault* action, and explains in plain words with the fault code in small print. |
| **Empty states** | E.g. "No telemetry yet. Connect hardware or press ▶ Play to record simulated data." Every empty state offers its next action. |
| **Tooltips** | Delay 400 ms, max 280px, include a "Learn more" link. They also show on keyboard focus, not only on hover. |

Icons: **Lucide** (SVG, from npm), 18px in panels and 20px in the top bar.
Icon-only buttons always have `aria-label` and a tooltip. Emoji are never used
as UI icons; emoji in this doc are for documentation only.

---

### The wizard follows the device

The wizard shows what the device says it can do (its `CAPABILITIES`,
[DEVICE_PROTOCOL.md §4](DEVICE_PROTOCOL.md)), never what a board name
suggests.

- **Network notice.** Before the first network connect in a browser, the
  wizard shows: *"Anyone on this network could connect to this device. Use it
  only on a network you trust, and keep the E-stop within reach."*
  ([ADR-0010](adr/0010-tcp-transport.md)). Nothing is sent until the user
  presses **I understand, connect**. The browser remembers that it was read,
  and the last 5 addresses (`localStorage`; when storage is blocked, nothing
  is remembered and everything still works).
- **Channels in plain words.** Step ② lists each channel's motor, encoder,
  what it can control and what it reports ("closed-loop stepper", "position
  and speed"). The *For a joint* column says whether it can drive one. An
  unknown type is shown as the device sent it.
- **Unsupported controls.** A channel without position control or a position
  reading is marked in step ③ ("can't hold a position"), and saving refuses it
  before anything is sent. On a device without `set_zero` in its `features`,
  step ④ shows the reason instead of *Set zero here*: use *Zero offset* in
  step ③. The supply voltage (`vbus`) isn't shown anywhere yet, so nothing
  hides it.
- **Errors in plain words.** `NOT_SUPPORTED` ("This board can't do that, so
  nothing was sent"), and over the network `HW_BUSY` ("Another computer is
  connected to the device at …"), `HW_TIMEOUT` and `HW_NOT_CONNECTED`, each
  with what to check. The code and the server's text stay in the details.

## 6. 3D viewport

- **Camera:** orbit / pan / zoom (OrbitControls), plus a **view cube** for
  Front, Top, Side and Iso, and **Frame robot** (`F`).
- **Grid:** 10 cm minor and 1 m major lines on the floor plane, fading with distance.
- **Robot materials:** soft PBR (roughness 0.5), with link colours taken from
  the robot file. The selected joint glows `--primary`, and collision parts
  glow `--danger`.
- **IK target:** a draggable sphere with a 3-axis gizmo. Colour shows its
  state: OK uses primary, clamped uses warn, unreachable uses danger.
- **Frames:** triads (RGB = XYZ) for the base and TCP by default. All joint
  frames are shown in Advanced mode.
- **Trail:** the TCP path while paths play, fading over 3 s.
- **Ghost robot** ✅ (hardware mode, motors on): translucent `--primary` at 25%
  opacity shows the commanded pose (`state.q_cmd`), with the solid model showing
  the measured pose (`state.q`). No shadows, never picked, not collision-checked.
  It hides whenever the motors are off (after a STOP `q_cmd` still holds the
  abandoned target). Tests read it through `window.__viewer`.

---

## 7. Telemetry graphs (Advanced · Phase 5)

✅ Built in P5-T7 (`frontend/src/ui/graphs/`), checked with axe in both themes
in `frontend/tests/e2e/telemetry-graphs.spec.ts`.

- ✅ **Basic / Advanced switch:** the **Advanced** button in the top bar, next
  to the theme button (`#btn-view`, `aria-pressed`, a chart icon; the word
  shows from 1536 px wide, below that it is the button's name and tooltip
  only, as the top bar is full). Basic is the default; the
  choice is remembered (`localStorage` `robosim.ui.advanced`) and mirrored on
  `<html data-view="basic|advanced">`. The dock (and the tuning panel, P5-T8)
  show only in Advanced (`ui/viewMode.ts`, which both subscribe to).
- ✅ **The dock:** at the bottom, between the side panel and the HUD. It starts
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

## 7a. Tuning panel (Advanced · Phase 5)

✅ Built in P5-T8 (`frontend/src/ui/tuning/`), checked with axe in both themes
in `frontend/tests/e2e/tuning.spec.ts`. What it sends (`hw.gains`, `hw.step`,
`hw.record.*`, `analysis.sysid`) is answered by the backend's tuning API
(P5-T6, [WEBSOCKET_API.md §5](WEBSOCKET_API.md#control-and-analysis--phase-5));
a backend without it answers `NOT_AVAILABLE`, which the panel puts in plain
words ("This version of the backend can't do that yet").

- **Where:** a collapsible card on the right, under the top bar and above the
  HUD, as wide as the HUD. Advanced mode only, collapsed by default: a
  **Tuning** header button (`aria-expanded`) and a one-line summary.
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

## 7b. Motor lab, calibration and servos (Advanced · Phase 7 area G)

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

## 8. Motion

- UI transitions take 150–200 ms with `ease-out`. Panels slide; nothing bounces.
- The robot motion itself is **never animated by the UI**: it shows the true
  simulated or measured pose.
- With `prefers-reduced-motion`, panel and tooltip transitions are turned off
  and the trail is hidden.

---

## 9. Accessibility checklist

- [ ] Contrast of at least 4.5:1 for text and 3:1 for UI parts, in both themes
- [ ] Every control is reachable by keyboard with a visible focus ring (`--primary`, 2px)
- [ ] Icon-only buttons have `aria-label`
- [ ] Status is never shown by colour alone (icon + text)
- [ ] Sliders are `input[type=range]` with `aria-valuetext` (e.g. "45 degrees")
- [ ] Fault banners and toasts use `role="alert"` / `aria-live="polite"`
- [ ] Clickable targets are at least 32px in dense panels and 44px for STOP and primary actions
- [ ] `prefers-reduced-motion` and `prefers-color-scheme` are respected (the user's choice is remembered)

## 10. Keyboard shortcuts

| Key | Action |
|---|---|
| `Space` | **STOP** (hardware) / pause path (simulation) |
| `H` | Go to home pose |
| `F` | Frame robot in view |
| `1`–`9` | Select joint; `←` `→` move it |
| `T` | Toggle the IK target gizmo |
| `A` | Toggle Basic / Advanced |
| `?` | Show all shortcuts |

---

## 11. First-run experience

1. Welcome card: "Pick a robot to start", with three cards (Two-link arm ·
   SCARA · 6-DOF arm), each with a thumbnail and difficulty tag.
2. A coach-mark tour (3 tips, can be skipped): *drag a slider* → *drag the
   target* → *press Play*.
3. A "Next steps" card in the right panel: *Make your own robot* (opens the
   [first-robot guide](GETTING_STARTED.md#make-your-own-robot)) · *Connect
   hardware*.
