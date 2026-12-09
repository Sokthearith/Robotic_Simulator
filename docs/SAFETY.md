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
> ✅ Phase 3: the UI for them (P3-T9, P3-T10). 🟡 The firmware on a real
> board and rule 6 on real hardware wait for the bench tests
> ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)). Simulation mode has no physical risk.
> ✅ Phase 4: network devices with the rules of §4 in the backend and
> FakeDevice (P4-T1), the firmware side (P4-T4, tested on the PC) and the UI
> notice (P4-T9); the path check of rule 7 (P4-T3, P4-H3) and synchronized
> moves (P4-H1).
> ✅ Phase 7 (area G): rules 11 and 12, in the backend against FakeDevice.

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
   and the pairs (`backend/tests/test_ws_motion.py`). ✅ Path check along the
   predicted synchronized motion since Phase 4 (P4-T3, P4-H3): a move that
   would collide on the way from the last command is refused too
   (`COLLISION` with `{pairs, at}`). The browser keeps its own copy for
   display only.
8. **Homing and zeroing** are explicit actions. The software never assumes an
   incremental encoder's position at power-up.
   ✅ Backend: `hw.set_zero {joint, value?}` is the explicit zeroing action,
   allowed only with the motors disabled. `hw.enable` starts from the
   position the device reports, and refuses one outside the joint limits.
   ✅ **Enable needs homing** (owner decision, 2026-12-08): `hw.enable` is
   refused with `HW_NOT_HOMED` (`details`: the joints) while a mapped joint
   isn't homed. The backend asks the device (`STATUS` `homed`) at every
   enable, so a device that restarted, or was reconnected, must be zeroed
   again. A device that can't home (no `set_zero` in its `features`) reports
   a position it vouches for (an absolute encoder, or a `zero_offset` in the
   mapping) and is exempt. The order is: motors off, move each joint by hand
   to its zero, *Set zero here* on each, then *Enable motors*.
9. **First motion after enable is slow:** the speed is capped at 25% until
   the user raises it.
   ✅ Backend: every `hw.enable` sets the cap to 25 % of each joint's
   velocity limit (each `SET_POSITION` carries `vel_max`); `hw.speed
   {fraction}` (0.05–1) raises it, and only while enabled. Since Phase 4
   (P4-H1) the moves are synchronized: no joint goes above its cap, and the
   faster joints are slowed so that all arrive together.
10. **One controller per device:** a second browser tab can only watch, and
    press **STOP**. Stopping is always allowed, from any tab.
11. **Bench motion is small, slow and confirmed** (Phase 7, ADR-0029). No
    calibration move, automatic tuning step or test pattern runs on a device
    before the user confirms, in this session, that the motor is **on the
    bench** (off the mechanism, or the joint free to turn) and the **E-stop is
    in reach** (`hw.bench.confirm`); until then they are refused with
    `BENCH_NOT_CONFIRMED` and nothing is sent. The confirmation is cleared by a
    disconnect or reconnect, a fault, STOP, a new robot and closing the tab
    (an `hw.bench` message says why). Every such move is **at most 15° (15 mm)
    from where it started, at ≤ 25 % of the joint's velocity limit**; a
    `TEST_MOVE` uses ≤ 25 % duty, and the channel is configured with a
    window of 15° + 5° around its start for the time of the step. Automatic
    tuning steps are ≤ 5° (5 mm), stop on overshoot, and a gain above 10× its
    starting value needs a second confirmation. Settings found are saved to
    the **hardware profile, never to the board's flash**; a fix the board
    sets at build time (a reversed motor of an open-loop stepper) is shown as
    "regenerate the sketch". **Power-on pose zeroing is not adopted**: rule 8
    stands. Programs stay simulator-only (`SIM_ONLY`).
    ✅ Backend and FakeDevice (P7-T23, P7-T25); tested so that nothing sent
    to the FakeDevice exceeds these bounds. 🟡 On a real board: HT-32 to
    HT-38 ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)).
12. **RC servos jump at enable** (Phase 7, ADR-0026). A hobby servo has no
    position feedback: when powered it moves at full speed to its pulse.
    Before **every** *Enable motors* on a robot with RC servo joints, the
    user confirms the list of servos and the angle each one will jump to (its
    park angle, from the profile's `servo.park`, else the mapping's zero):
    `hw.enable` without that exact list in `confirm_servos` is refused with
    `CONFIRM_NEEDED` (`details.servos`) and nothing is sent. Servos count as
    homed. A joint with **no motor** (encoder only) is configured and
    streamed but never enabled or moved.
    ✅ Backend and FakeDevice (P7-T20). 🟡 On a real board: HT-36.

## 3. Bench-test procedure for new hardware (Phase 3)

1. Motor **disconnected from the mechanism** (or with a flag on the shaft) and current limit set low.
2. Connect, check `HELLO_ACK` and `CAPABILITIES`.
3. Jog ±5° (`hw.jog`, at most 5° or 5 mm) and check the direction and scale against reality.
4. Pull the USB cable while moving: motion must stop within `watchdog_ms`.
5. Block the motor by hand at low current: a following-error fault must appear.
6. Press the physical E-stop: power is cut and `ESTOP` is reported.
7. Only then attach the mechanism and set the real limits.

## 4. Network devices (Wi-Fi)

A board can also be connected over the network instead of a USB cable
(Phase 4, [ADR-0010](adr/0010-tcp-transport.md)). A cable is private: only
the computer at the other end can talk to the board. A network is not, so
these rules apply on top of §2:

- **Only on a network you trust**, such as your home or your own lab
  network. There is **no password** in protocol v0: anyone on the same
  network who finds the device could connect and move it while no one else
  is connected. The data isn't encrypted either. Before the first network
  connect the UI says so (✅ P4-T9): *"Anyone on this network could connect to this
  device. Use it only on a network you trust, and keep the E-stop within
  reach."* A school or office network needs a pairing code or TLS first
  (ADR-0010, options 2 and 3).
- **A lost link is the watchdog.** Wi-Fi drops, a router reboots, a laptop
  sleeps: to the device that is just a host that went silent. Within
  `watchdog_ms` it stops every enabled channel and latches `WATCHDOG`
  (rule 3), exactly as when a USB cable is pulled, and motion needs
  *Clear fault* and *Enable motors* again (rule 4). A network adds delay, so
  the ACK timeout is 300 ms instead of 100 ms; the watchdog does not change.
- **The E-stop is the last layer.** A software STOP has to travel over the
  network, and the network may be the thing that failed. Keep the physical
  E-stop (§1) within reach whenever a network device is enabled.
- **One computer at a time.** While one client is connected, the device
  answers any other connection with `# busy` and closes it; the backend
  shows "another computer is connected to this device" (`HW_BUSY`). Rule 10
  (one controller, STOP from any tab) holds inside that one backend.
- **The backend doesn't open a port.** It connects out to the device and
  still listens on `127.0.0.1` only.
- **Wi-Fi passwords stay out of the repository.** They live in a
  git-ignored `wifi_secrets.h` on the board (P4-T4).

Bench test HT-7 (owner only): over Wi-Fi, jog ±5°, then switch the router
off; motion must stop within `watchdog_ms` with `WATCHDOG` latched.
