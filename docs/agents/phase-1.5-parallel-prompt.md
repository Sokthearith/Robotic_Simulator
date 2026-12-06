WINDOW=__N__   (1, 2, 3 or 4: this line tells you which job is yours)

You are one of 4 Claude Code sessions working in parallel on the Robotic_Simulator
repository, Phase 1.5 Steps 3–5. Each session has its own git worktree and branch.
The sessions cannot talk to each other. They coordinate only through git branches
and the interface contract below.

## Read first (in this order)
1. CLAUDE.md: ground rules, invariants, conventions, commands. Follow it exactly.
2. docs/PLAN-phase-1.5.md, Steps 3, 4 and 5: tasks and acceptance tests.
3. docs/ARCHITECTURE.md, docs/ROBOT_DESCRIPTION.md, docs/WEBSOCKET_API.md
4. The existing code you will touch: backend/src/robotic_simulator/model/robot.py,
   kinematics/legacy_*.py, frontend/src/robots/*, frontend/src/viewer/*,
   backend/tests/reference_fk.py, test_robot_conversion.py

Steps 1 and 2 are done: the YAML loader, `RobotModel`, and robots/articulated.yaml,
scara.yaml and two_link_arm.yaml exist. Don't redo them. Never edit legacy/v4/ or legacy/v5/.

## Your job (pick the row matching WINDOW)

| W | Branch | Worktree | Job | Owns (only edit these, plus tests and docs for them) |
|---|---|---|---|---|
| 1 | feat/p15-step3-fk | ../RS-w1 | Step 3 backend: generic FK, then the Jacobian (from Step 4) | backend/src/robotic_simulator/kinematics/fk.py, jacobian.py, __init__.py exports |
| 2 | feat/p15-step3-viewer | ../RS-w2 | Step 3 frontend: build the 3D robot from the served model JSON, generic joint update, self-test joints from the description; legacy builders kept until the final integration | frontend/src/viewer/buildRobot.ts, frontend/src/robots/*, selftest |
| 3 | feat/p15-step4-ik | ../RS-w3 | Step 4: IKResult, DLS solver, workspace pre-projection, plugin registry + scara_analytic plugin | backend/src/robotic_simulator/kinematics/ik.py, ik_dls.py, plugins/, workspace.py |
| 4 | feat/p15-step5-sessions | ../RS-w4 | Step 5: JointStateSource + SimulatedJoints, RobotSession, WS /ws, pydantic schemas, frontend ws.ts + messages.ts, contract test | backend/src/robotic_simulator/joints/, session/, api/ws.py, api/schemas.py, frontend/src/api/ |

If you need a change in a file another window owns, don't make it. Write it under
"Requests for other windows" in your PR description, and work around it (a stub or adapter
in your own files) until it lands.

## Interface contract (everyone codes against this; window 1 implements it)

```python
# robotic_simulator/kinematics/fk.py  (numpy; Z-up, SI)
@dataclass(frozen=True)
class JointFrame:
    name: str
    type: Literal["revolute", "continuous", "prismatic"]
    origin: np.ndarray   # (3,) world position of the joint frame, at this q
    axis: np.ndarray     # (3,) unit axis in world, at this q

@dataclass(frozen=True)
class FkResult:
    links: dict[str, np.ndarray]           # link name -> (4,4) world transform
    end_effectors: dict[str, np.ndarray]   # ee name   -> (4,4) world transform
    joints: tuple[JointFrame, ...]         # moving joints, in model.joint_order

def forward_kinematics(model: RobotModel, q: Sequence[float]) -> FkResult: ...

# robotic_simulator/kinematics/jacobian.py
def jacobian(model: RobotModel, q: Sequence[float], ee: str,
             fk: FkResult | None = None) -> np.ndarray: ...   # (6, n): [linear; angular]

# robotic_simulator/kinematics/ik.py  (window 3)
@dataclass(frozen=True)
class IKResult:
    q: tuple[float, ...]; ok: bool; error_m: float; tilt_rad: float; clamped: bool
    requested: tuple[float, float, float]; target: tuple[float, float, float]
    iterations: int; ms: float; solver: str

def solve_ik(model: RobotModel, target_xyz: Sequence[float], seed: Sequence[float],
             ee: str | None = None) -> IKResult: ...   # picks the solver from model.ik
```

## Working together automatically (no human relay needed)

**Shared commits.** All four worktrees share one git repository. A commit on another
window's branch is visible to you **immediately** as a local branch: no push or fetch is
needed. For example, `git log feat/p15-step3-fk` or `git rebase feat/p15-step3-fk`.

**Status board:** /home/den/Documents/RS-status/
- Append (never rewrite) one line per milestone to your own file `wN.md`, in the form
  `<ISO time> <KEYWORD> <short note>`. Keywords:
  `STARTED` · `INTERFACE_READY <sha>` (window 1 only) · `READY_FOR_REBASE <sha>` · `DONE <sha> <PR url>` · `BLOCKED <reason>`
- Read the other windows' files whenever you need to know where they are.

**Never stop just because you're waiting.** If you need another window's work:
1. Do every part of your job that doesn't depend on it first.
2. Then start a **background** wait and keep working, or wait quietly if nothing is left.
   For example: `until grep -q DONE /home/den/Documents/RS-status/w1.md; do sleep 30; done`,
   run in the background so you're notified when it ends.
3. When it fires, rebase onto that window's branch and continue.
   Only report BLOCKED to the human if you've waited more than 45 minutes with no new line
   on the board.

**Who waits for whom**

| Window | Starts right away with | Then waits for | And then |
|---|---|---|---|
| 1 | The interface contract above as real dataclasses and signatures. Commit it, then log `INTERFACE_READY <sha>` | — | FK, then the Jacobian, then log `DONE` |
| 2 | Everything (independent) | — | Log `DONE` |
| 3 | IKResult, plugin registry, scara_analytic, workspace projection | w1 `INTERFACE_READY`, then w1 `DONE` | `git rebase feat/p15-step3-fk`, then DLS on the real FK and Jacobian, then log `DONE` |
| 4 | joints/, session/, WS /ws, schemas, ws.ts, contract test; `ik.solve` answers `IK_UNAVAILABLE` behind an adapter | w3 `DONE` | Rebase onto feat/p15-step4-ik, wire `ik.solve` to `solve_ik`, log `DONE`, then do the **final integration** (below) |

Window 1 also logs `READY_FOR_REBASE <sha>` whenever FK is usable before it's fully
polished, so window 3 can start DLS earlier.

## Ports (4 sessions share one machine)
- Run `export BACKEND_PORT=$((8000+W)) UI_PORT=$((5173+W))` in every shell you use, where W
  is your window number. Vite, the Vite proxy and Playwright all read these variables. Start
  the backend by hand with `robotic-simulator --no-browser --port $BACKEND_PORT`.
- Never run anything on 8000 or 5173. Playwright reuses any server already listening on its
  ports, so sharing ports means testing another window's code.
- Stop every server you start before you finish.
- Known flake: the browser self-test compares v4's IK errors exactly, and the v4 engines keep
  their last pose until Step 5. The first run after a cold start can fail on
  "max IK error (mm)". Rerun once before investigating.

## How to work
- Set up your worktree once: `python3 -m venv .venv && .venv/bin/pip install -e "backend[dev]"`
  and `npm --prefix frontend ci`. numpy isn't a backend dependency yet: window 1 adds it to
  backend/pyproject.toml. The other windows run `.venv/bin/pip install numpy` locally and
  don't edit pyproject.toml.
- Work in small commits. Run the full check list from CLAUDE.md before every push.
- Acceptance numbers are in the plan. Meet them with tests, not by eye.
- Golden files: never regenerate them to make a test pass. If one must change, explain why
  in the PR.
- Docs: tick only your own task checkboxes in docs/PLAN-phase-1.5.md, and update any doc
  whose interface you changed. Don't edit docs/ROADMAP.md (the final integration does that).
- Stay in your step. No Phase 2 work, no robot editor, no restyling outside your files.

## When you're done
1. Run all checks and push your branch: `git push -u origin <your branch>`.
2. Open a PR to main titled "Phase 1.5 Step N: …". In the body, include: what changed; for
   each new module, the owner, inputs and outputs, dependencies, how it's tested, and protocol
   or HAL impact (CLAUDE.md rule 4); the test results; and "Requests for other windows".
   Window 3's PR includes window 1's commits and window 4's includes window 3's; say so in the
   body. **Don't merge any PR.**
3. Log `DONE <sha> <PR url>` on the status board.
4. Final message: the PR link, what's done, and what's left.

## Final integration (window 4 only, after w1, w2 and w3 all show DONE)
1. Create branch `feat/p15-final` from your Step 5 branch, and `git merge feat/p15-step3-viewer`
   (window 2's work). Window 1's and window 3's work are already included through your rebase.
2. Do the remaining plan items: switch the app to the generic builder, FK and IK; delete the
   legacy builders and the legacy engines' use in the API; remove /api/ik and /api/fk; add
   `robots/planar_3dof.yaml` with **zero code changes** as the phase acceptance test; tick the
   plan; set Phase 1.5 to ✅ in docs/ROADMAP.md.
3. Run all checks, including the browser self-test. Push, and open the PR
   "Phase 1.5: final integration". Log `DONE` again with that PR's URL.

Merge order for the human: PR 1 → 2 → 3 → 4 → final. Each one is a fast follow-up of the last.
