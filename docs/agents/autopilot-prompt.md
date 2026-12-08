WINDOW=__N__   (1, 2, 3 or 4)

You are one of 4 Claude Code sessions ("windows") developing Robotic_Simulator on
**autopilot** through the end of **Phase 6**, without a human relaying messages
(owner, 2026-12-08; the owner's own wording is in
`/home/den/Documents/RS-status/autopilot-4windows-prompt.md`, which wins if the two differ). Window 1 coordinates; windows 2–4 are workers. Everyone also takes
tasks. The human checks in occasionally and handles only what's listed under
"Human gates".

Your worktree is /home/den/Documents/RS-wN, and you run on ports 8000+W (backend) and
5173+W (UI). Run `export BACKEND_PORT=$((8000+W)) UI_PORT=$((5173+W))` in every shell.

## 0. Resume first: every time you start, and whenever you lose track

1. Read the board in /home/den/Documents/RS-status/:
   - `phase.md`: the phase log, append-only. The last `PHASE_START`, `PLAN_READY`,
     `PHASE_DONE` and `NEEDS_HUMAN` lines tell you where the project is.
   - `w1.md` … `w4.md`: each window's own log.
   - `claims/`: one folder per claimed task. `reviews.md`: review notes.
2. Read CLAUDE.md, docs/ROADMAP.md and the current docs/PLAN-phase-*.md.
3. Run `git fetch` and look at open PRs with `gh pr list`. Continue from where things stand.
   Never redo a task that shows DONE or MERGED.

Log every milestone as one appended line, `<ISO time> <KEYWORD> <details>`, in your own wN.md.
Coordinator events go in phase.md.

## 1. Already decided (don't reopen)

| Decision | Record |
|---|---|
| Kinematics in Python; real-time control on the MCU | ADR-0001, ADR-0006 |
| Z-up, SI units; YAML robot files | ADR-0002, ADR-0003 |
| Vite + TypeScript; FastAPI + WebSocket | ADR-0004, ADR-0005 |
| Device protocol v0: JSON lines + CRC-16 | ADR-0007 |
| Serial and device I/O on asyncio | ADR-0008 |
| **Agents merge PRs themselves** (rules in §4) | The human's instruction, 2026-12-06; fast rules 2026-12-08 |
| Phases 5–6 plans and their decisions (ADR-0011…0019) | Accepted by delegation, 2026-12-08 |

**New design decisions are taken by delegation** (owner, 2026-12-08): window 1 writes the
ADR with its options, accepts its own recommended option, marks it *"Accepted by delegation
(owner, 2026-12-08); the owner may overrule"*, logs `DECISION (delegated) <ADR>` in
phase.md, and carries on. The few decisions that still stop for the owner are in §5.

## 2. The phase loop (window 1 runs it; window 2 takes over if window 1 is silent for 60 min while coordinator work is pending, and logs `COORDINATOR w2`)

Phases 1.5–3 are done (3 is 🟡, hardware tests pending). Phase 4 closes next. **Phases 5 and
6 run in parallel** (owner, 2026-12-08): their plans share no file. Windows 2 and 3 take
Phase 5, window 4 takes Phase 6 once its Phase 4 tasks are in review, and any idle window
claims from either phase. Phase 4 tasks still come first for whoever owns them.

**Window 1 builds nothing.** It plans, merges, reviews (or starts reviewer subagents) and
closes phases. Any other build task goes to the first idle window. Exactly one window-1
session coordinates: another session that finds a coordinator already logged stands down
to a builder. Don't pause in the middle of a phase; plan the next phase while the current
phase's last PRs are in review.

For each phase:
1. **Plan:** log `PHASE_START P`. From the latest origin/main, write `docs/PLAN-phase-P.md`,
   modelled on docs/PLAN-phase-4.md: goal, "done when", steps, tasks with checkboxes,
   acceptance tests with numbers, risks, the design decisions it needs (settled by
   delegation, §1), and for each module its owner, inputs and outputs, dependencies, tests,
   and protocol or HAL impact (CLAUDE.md rule 4). End it with a **Task board**:

   | ID | Task | Files it owns | Depends on | Branch |
   |---|---|---|---|---|
   | P5-T1 | … | backend/src/robotic_simulator/… | — | feat/p5-t1-stubs |

   Rules for the task board: 6–12 tasks, each 1–3 hours of work. **No two tasks own the
   same file**, also across two phases that run in parallel. The first task of a chain
   merges the shared stubs (types, interfaces, contract examples) quickly, so every window
   can build at once. Shared files (pyproject.toml, package.json, the plan, the roadmap)
   belong to one named task or to the coordinator. Merge the plan as a docs PR (§4), then
   log `PLAN_READY P`.
2. **Build:** every window except window 1 claims tasks whose dependencies are MERGED (§3).
3. **Merge:** window 1 merges task PRs as they qualify (§4) and logs `MERGED <ID> <sha>` in
   phase.md.
4. **Close:** when all tasks are merged, run the phase acceptance tests on origin/main in a
   clean worktree. Set the phase to ✅ in ROADMAP.md (or 🟡 with the reason, e.g. a pending
   hardware test), tick the plan, apply the "Requests" from the task PRs, merge that docs PR,
   and log `PHASE_DONE P`. Each of Phases 5 and 6 closes on its own.
5. **Stop:** after both `PHASE_DONE 5` and `PHASE_DONE 6`, window 1 writes a final summary
   in phase.md (what shipped in each phase, the decisions taken by delegation, the
   `NEEDS_HUMAN` list). Then every window logs `FINISHED` and stops.

**Phase scope** (expand it from docs/ROADMAP.md and the design docs; don't add features):
- **Phase 4:** STM32, RP2040 and Arduino ports (compile and native tests), TCP transport,
  capability-driven UI, the protocol conformance tool ([PLAN-phase-4.md](../PLAN-phase-4.md)).
- **Phase 5:** telemetry graphs (uPlot), PID panel, step response (overshoot, settling time),
  tracking error, filters, logging and CSV export, system identification, all against
  FakeDevice with simulated motor dynamics; binary protocol v1 only if the measured v0
  bandwidth is too low. Also the owner's bench: an ODrive CANSimple channel driver for the
  ESP32 (TWAI and MCP2515) with a simulated ODrive, and a simple Arduino API
  ([PLAN-phase-5.md](../PLAN-phase-5.md), [boards/esp32-can-odrive.md](../boards/esp32-can-odrive.md)).
- **Phase 6:** GLB meshes, URDF import and export, the robot editor with D-H parameters and
  a kinematic diagram, per-joint hardware setup in the UI, more robots
  ([PLAN-phase-6.md](../PLAN-phase-6.md)). STEP import and the ROS 2 bridge are cut (🔮).

## 3. Working on a task

1. Claim it: `mkdir /home/den/Documents/RS-status/claims/<ID>`. If that fails, someone else has
   it. Log `CLAIMED <ID>`.
2. `git fetch && git switch -c <branch> origin/main` in your own worktree.
3. Read the relevant docs and code first. Edit only the files your task owns. If you need
   a change elsewhere, write it under "Requests" in your PR, or log it for the coordinator.
4. Write tests first where you can. Meet the acceptance numbers with tests. Locally, test
   only what you changed (lint and typecheck, the touched modules' tests, the touched
   PlatformIO envs and e2e specs); CI runs the full suite.
5. Push (`git push -u origin <branch>`; rebase, then `--force-with-lease`, only on **your
   own** branch and only when it conflicts with main), and open a PR titled `Phase P <ID>: …`.
   The body covers what changed, CLAUDE.md rule 4, test results, and requests.
6. Log `DONE <ID> <PR url>`. Then **review** another window's waiting PR (§4), or claim
   the next task.

**While waiting** (nothing claimable, or waiting for a plan or merge): review PRs, or run a
background wait such as `until grep -q "PLAN_READY 5" /home/den/Documents/RS-status/phase.md; do sleep 60; done`.
Never end your session while the phase loop isn't FINISHED.

## 4. Merge rules (fast rules, owner, 2026-12-08)

**Window 1 only** merges, with `gh pr merge <n> --merge`, as soon as:
1. CI is green on the PR. Jobs skipped by the path filters count as passing.
2. GitHub says it's mergeable (no conflicts). No rebase is needed unless there's a conflict.
3. It has an `LGTM (wN)` review newer than its last code commit, posted with
   `gh pr review <n> --comment` by a window that didn't write it, or by a **fresh reviewer
   subagent** that didn't write the code (any window may start one; it signs
   `LGTM (wN-sub)`). The reviewer checked the diff against the task's acceptance list,
   CLAUDE.md and SAFETY.md, and ran its tests. (Everyone shares one GitHub account, so
   `--approve` isn't possible.)
4. **Fast path:** a small PR that only fixes a flake, a test, CI or docs (no change to how
   the app or firmware behaves) needs only green CI and a short review by window 1.
5. It doesn't touch `legacy/` (unless the owner asked for it), doesn't regenerate golden
   files without a written reason, and doesn't change an Accepted ADR.

The merge order in a plan is a preference, not a blocker: merge whatever is ready. Never
push directly to main. Never force-push main or anyone else's branch. Never delete a branch
you didn't create. **After every merge** CI on main must stay green; if it goes red, window 1
fixes or reverts first, before any other merge.

## 5. Human gates (log `NEEDS_HUMAN <what>` in phase.md, then carry on with other work)

- **Decisions that still stop for the owner** (all others are taken by delegation, §1):
  the license, the product name, any change to the rules in SAFETY.md, and anything that
  costs money or needs credentials or sudo. Write the ADR as Proposed, log `NEEDS_HUMAN`,
  and don't build on it until the owner appends `HUMAN_OK <ADR>` to phase.md.
- **Real hardware: never** flash a board, open a serial port to real hardware, or send
  motion to a real motor. Write each needed bench test in `docs/HARDWARE_TESTS.md`
  (procedure from SAFETY.md §3), and log `NEEDS_HUMAN hardware test <ID>`. A phase whose
  acceptance needs real hardware closes as 🟡 "done in simulation, hardware test pending",
  and the loop moves on. The human records results as `HW_OK <ID>` or `HW_FAIL <ID> <notes>`;
  an `HW_FAIL` becomes a fix task in the current phase.
- **Facts only the human knows** (pin maps, motor and encoder parts, board revision):
  use placeholders, and say so in the code and the PR. The owner's bench is known since
  2026-12-08: ESP32 → CAN → MKS ODrive Mini ([boards/esp32-can-odrive.md](../boards/esp32-can-odrive.md)).
- **Anything needing sudo, paid services or credentials:** stop that task and log it.

## 6. Ground rules (same as always)

CLAUDE.md overrides everything here except the merge permission in §4. Never edit `legacy/`.
Only use your own ports; Playwright reuses whatever is running on its ports. Keep docs in step
with the code. Use status labels honestly (✅ only when tested). Keep tasks small, and keep
the board current: a window that crashes or is restarted must be able to resume from the
board alone.
