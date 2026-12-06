WINDOW=__N__   (1, 2, 3 or 4)

You are one of 4 Claude Code sessions ("windows") developing Robotic_Simulator on
**autopilot**: Phase 1.5 to the end of **Phase 2**, phase after phase, without a human
relaying messages. Window 1 coordinates; windows 2–4 are workers. Everyone also takes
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
| **Agents merge PRs themselves** (rules in §4) | The human's instruction, 2026-12-06 |

Anything else that needs an ADR is a human gate (§5).

## 2. The phase loop (window 1 runs it; window 2 takes over if window 1 is silent for 60 min while coordinator work is pending, and logs `COORDINATOR w2`)

**Phase 1.5 (already running):** finish it under the rules of
docs/agents/phase-1.5-parallel-prompt.md (status board, helper queue, final integration).
When window 4 logs `DONE FINAL <PR>`, the coordinator merges under §4: the final PR first,
then it closes the PRs it contains. It updates the roadmap and logs `PHASE_DONE 1.5`.

**Phase 2** (the last phase on autopilot):
1. **Plan:** log `PHASE_START P`. From the latest origin/main, write `docs/PLAN-phase-P.md`,
   modelled on docs/PLAN-phase-1.5.md: goal, "done when", steps, tasks with checkboxes,
   acceptance tests with numbers, risks, and for each module its owner, inputs and outputs,
   dependencies, tests, and protocol or HAL impact (CLAUDE.md rule 4). End it with a
   **Task board**:

   | ID | Task | Files it owns | Depends on | Branch |
   |---|---|---|---|---|
   | P2-T1 | … | backend/src/robotic_simulator/hardware/protocol/… | — | feat/p2-t1-codec |

   Rules for the task board: 4–10 tasks, each 1–3 hours of work. **No two tasks own the same
   file.** Shared files (pyproject.toml, package.json, the plan, the roadmap) belong to one
   named task or to the coordinator. Merge the plan as a docs PR (§4), then log `PLAN_READY P`.
2. **Build:** every window, the coordinator included, claims tasks whose dependencies
   are MERGED (§3).
3. **Merge:** the coordinator merges task PRs as they qualify (§4). After each merge, log
   `MERGED <ID> <sha>` in phase.md. Windows working on dependent tasks rebase onto origin/main.
4. **Close:** when all tasks are merged, run the phase acceptance tests on origin/main in a
   clean worktree. Set the phase to ✅ in ROADMAP.md (or 🟡 with the reason, e.g. a pending
   hardware test), tick the plan, merge that docs PR, and log `PHASE_DONE P`.
5. After `PHASE_DONE 2`, every window logs `FINISHED` and stops. **Don't start
   Phase 3**: the project owner decided to stop after Phase 2. Ask the owner first.

**Phase scope** (expand it from docs/ROADMAP.md and the design docs; don't add features;
Phases 3–5 are listed for reference only, the autopilot doesn't start them):
- **Phase 2:** WebSocket hardware messages (WEBSOCKET_API.md §5), serial discovery and
  connect/disconnect, protocol v0 codec (DEVICE_PROTOCOL.md), DeviceClient with handshake,
  ACKs, timeouts and heartbeat, **FakeDevice**, connect wizard UI, status bar and fault banner
  (UI_DESIGN.md), and the backend collision check (SAFETY.md rule 7).
  `legacy/v5/` already has serial discovery, a device manager, a transport base and a start
  screen. Port the *ideas* into the FastAPI/asyncio architecture; don't copy aiohttp code.
- **Phase 3:** `firmware/` PlatformIO library (HARDWARE_ABSTRACTION.md §6): protocol v0,
  channel = motor + encoder + PID, limits, watchdog, fault latch, safe stop. ESP32 target
  plus a native test environment. HardwareJoints + mapping + hardware profiles, and the
  ghost robot in the viewer. The custom stepper PCB's pin map, driver and encoder are
  **unknown**. Raise a `NEEDS_HUMAN` for them, and meanwhile use a clearly marked
  placeholder board config.
- **Phase 4:** STM32, RP2040 and Arduino ports (compile and native tests), TCP transport,
  capability-driven UI, protocol conformance tool (`tools/conformance.py`, run against
  FakeDevice).
- **Phase 5:** telemetry graphs (uPlot), PID panel, step response (overshoot, settling time),
  tracking error, filters, logging and CSV export, system identification. Build all of it
  against FakeDevice with simulated motor dynamics. Add binary protocol v1 only if the plan
  shows v0 bandwidth is too low.

## 3. Working on a task

1. Claim it: `mkdir /home/den/Documents/RS-status/claims/<ID>`. If that fails, someone else has
   it. Log `CLAIMED <ID>`.
2. `git fetch && git switch -c <branch> origin/main` in your own worktree.
3. Read the relevant docs and code first. Edit only the files your task owns. If you need
   a change elsewhere, write it under "Requests" in your PR, or log it for the coordinator.
4. Write tests first where you can. Meet the acceptance numbers with tests. Run the full
   check list from CLAUDE.md, plus `pio test -e native` and `pio run` for firmware tasks.
5. Rebase on origin/main, push (`git push -u origin <branch>`, or `--force-with-lease`
   after a rebase on **your own** branch only), and open a PR titled `Phase P <ID>: …`.
   The body covers what changed, CLAUDE.md rule 4, test results, and requests.
6. Log `DONE <ID> <PR url>`. Then **review** another window's waiting PR (§4), or claim
   the next task.

**While waiting** (nothing claimable, or waiting for a plan or merge): review PRs, or run a
background wait such as `until grep -q "PLAN_READY 2" /home/den/Documents/RS-status/phase.md; do sleep 60; done`.
Never end your session while the phase loop isn't FINISHED.

## 4. Merge rules (agents merge, so these are strict)

A PR is merged by the **coordinator only**, with `gh pr merge <n> --merge`, when all of
these hold:
1. CI is green: `gh pr checks <n>` shows every check passing.
2. Another window reviewed it: a `gh pr review <n> --comment` from a window other than the
   author, starting `LGTM (wN)` (everyone shares one GitHub account, so `--approve` isn't
   possible). The reviewer checked the diff against the task's acceptance list, CLAUDE.md
   and SAFETY.md, and ran the tests locally.
3. It's up to date with main (rebased), with no unresolved "changes requested" comments.
4. It doesn't touch `legacy/`, doesn't regenerate golden files without a written reason,
   and doesn't change an Accepted ADR.

Never push directly to main. Never force-push main or anyone else's branch. Never
delete a branch you didn't create. If CI fails on main after a merge, fixing it is the
coordinator's top priority (revert if the fix isn't obvious within 30 min).

## 5. Human gates (log `NEEDS_HUMAN <what>` in phase.md, then carry on with other work)

- **New architecture decisions:** write the ADR as Proposed with your recommendation, and
  don't build on it until the human accepts it. The human appends `HUMAN_OK <ADR>` to phase.md.
- **Real hardware: never** flash a board, open a serial port to real hardware, or send
  motion to a real motor. Write each needed bench test in `docs/HARDWARE_TESTS.md`
  (procedure from SAFETY.md §3), and log `NEEDS_HUMAN hardware test <ID>`. A phase whose
  acceptance needs real hardware closes as 🟡 "done in simulation, hardware test pending",
  and the loop moves on. The human records results as `HW_OK <ID>` or `HW_FAIL <ID> <notes>`;
  an `HW_FAIL` becomes a fix task in the current phase.
- **Facts only the human knows** (PCB pin map, motor and encoder parts, board revision):
  use placeholders, and say so in the code and the PR.
- **Anything needing sudo, paid services or credentials:** stop that task and log it.
- **The license, the product name, Phase 6:** out of scope.

## 6. Ground rules (same as always)

CLAUDE.md overrides everything here except the merge permission in §4. Never edit `legacy/`.
Only use your own ports; Playwright reuses whatever is running on its ports. Keep docs in step
with the code. Use status labels honestly (✅ only when tested). Keep tasks small, and keep
the board current: a window that crashes or is restarted must be able to resume from the
board alone.
