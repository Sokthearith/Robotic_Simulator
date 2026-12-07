# 🛑 Safety

> Real motors can pinch fingers, break parts and start fires. Software can
> fail. Safety is layered so that **no single failure** (browser crash, USB
> unplugged, backend bug, firmware bug) can cause uncontrolled motion.
>
> Status: 🟡 Phase 2 implements the backend and FakeDevice side: rule 1
> (STOP `disable` right after the handshake), rules 3–5 (watchdog latch,
> fault latch, STOP on close, disconnect and exit), the rule 7 check and
> rule 10 (one controller, STOP from any tab), with the STOP button (`Space`)
> and fault banner in the UI. ✅ Phase 3 (P3-T8) adds motion on hardware in
> the backend's WebSocket API, against FakeDevice: an explicit `hw.enable`
> (rule 1), the robot file's limits sent in `CONFIGURE_JOINT` and checked by
> the backend (rule 2), enable again after a fault (rule 4), `hw.set_zero`
> only with the motors off (rule 8), **colliding targets rejected** (rule 7)
> and the **25 % speed cap** after every enable (rule 9).
> 📋 Phase 3: the UI for them (P3-T9, P3-T10), the firmware on a real board,
> rule 6 on real hardware. Simulation mode has no physical risk.

## 1. Layers of protection

```mermaid
flowchart LR
    U[User] --> UI["UI<br/>Enable step · STOP button · Space key"]
    UI --> BE["Backend<br/>limit, velocity, collision checks · device ownership"]
    BE --> FW["Firmware<br/>limits · watchdog · following-error · fault latch"]
    FW --> HW["Hardware<br/>⚠ physical E-stop cuts motor power"]
```

| Layer | Protects against | Mechanism |
|---|---|---|
| **Physical E-stop** | Everything above failing | A latching mushroom switch that cuts **motor power**, not just a signal. **Strongly recommended for any robot that can hurt you.** |
| **Firmware** | Backend or link failures, bad commands | Limits enforced on the device, watchdog stop, following-error detection, latched faults, E-stop input |
| **Backend** | UI bugs, unsafe targets | Rejects out-of-limit or colliding commands, rate-limits velocity, one owner per device |
| **UI** | User mistakes | Explicit *Enable motors*, always-visible STOP, ghost preview of the target |

A **software STOP is not an emergency stop.** It's a convenience. Real
emergency stopping needs the physical switch.

## 2. Rules (must hold for every release with hardware support)

1. **Motors start disabled.** After connecting, motion needs an explicit
   *Enable motors* action. Reconnecting always disables.
   ✅ Backend: `hw.enable` is the only way to enable, per session; a new
   session (reconnect), leaving hardware mode, a new robot, a fault or a
   STOP all need it again ([WEBSOCKET_API.md §5](WEBSOCKET_API.md)).
2. **The device enforces limits** (position, velocity, acceleration), using
   values sent in `CONFIGURE_JOINT`. The backend checks them as well.
   ✅ Backend: `hw.enable` sends each mapped joint's `lower`, `upper`,
   `velocity` and `acceleration` from the robot file (all four are needed;
   every file in `robots/` has them) through the mapping, and refuses a
   target outside the position limits with `OUT_OF_LIMITS` before sending
   anything.
3. **Watchdog:** if the device hears nothing for `watchdog_ms` (default 250 ms),
   it stops on its own and latches a `WATCHDOG` fault (rule 4), so motion
   doesn't resume by itself when the link comes back.
4. **Faults latch:** a fault stops motion and stays until cleared. After
   clearing, the user must enable again.
   ✅ Backend: a fault on a mapped device ends the session's *enabled*;
   `hw.enable` refuses with `HW_FAULT` while one is latched.
5. **Closing the UI, disconnecting or the backend exiting** sends `STOP`, and
   the device watchdog covers the case where that fails.
6. **Following error:** if the actual position lags the target beyond a
   threshold, the device treats it as a stall or collision and disables.
7. **Collision check before commanding (backend):** in hardware mode, targets
   that collide with the robot itself or the floor are rejected.
   ✅ The check runs in the backend since Phase 2:
   `robotic_simulator.collision.check(model, fk)`. It is v4's check, driven by
   the robot file's `collision` block, and it finds exactly v4's contacts on
   the v4 sweep and the browser's contacts at 2,000+ recorded poses
   (`backend/tests/test_collision.py`). One check of the 6-DOF arm takes about
   2 ms. ✅ Since Phase 3 (P3-T8), every hardware target (`joints.command`,
   `joints.home`, `ik.solve` with `apply`, `hw.jog`) is checked at the target
   before anything is sent, and a colliding one is refused with `COLLISION`
   and the pairs (`backend/tests/test_ws_motion.py`). 📋 The path between
   the current pose and the target isn't checked yet. The browser keeps its
   own copy for display only.
8. **Homing and zeroing** are explicit actions. The software never assumes an
   incremental encoder's position at power-up.
   ✅ Backend: `hw.set_zero {joint, value?}` is the explicit zeroing action,
   allowed only with the motors disabled. `hw.enable` starts from the
   position the device reports, and refuses one outside the joint limits.
9. **First motion after enable is slow:** the speed is capped at 25% until
   the user raises it.
   ✅ Backend: every `hw.enable` sets the cap to 25 % of each joint's
   velocity limit (each `SET_POSITION` carries `vel_max`); `hw.speed
   {fraction}` (0.05–1) raises it, and only while enabled.
10. **One controller per device:** a second browser tab can only watch, and
    press **STOP**. Stopping is always allowed, from any tab.

## 3. Bench-test procedure for new hardware (Phase 3)

1. Motor **disconnected from the mechanism** (or with a flag on the shaft) and current limit set low.
2. Connect, check `HELLO_ACK` and `CAPABILITIES`.
3. Jog ±5° (`hw.jog`, at most 5° or 5 mm) and check the direction and scale against reality.
4. Pull the USB cable while moving: motion must stop within `watchdog_ms`.
5. Block the motor by hand at low current: a following-error fault must appear.
6. Press the physical E-stop: power is cut and `ESTOP` is reported.
7. Only then attach the mechanism and set the real limits.
