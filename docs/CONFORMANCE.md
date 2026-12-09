# ✅ Test your board: the conformance tool

> **Status:** ✅ Phase 4 (P4-T10). The tool and every check pass against
> FakeDevice and the firmware's PC build (`native_device`), over a
> pseudo-terminal and over TCP, in CI. Since Phase 6 it runs in either
> encoding, v0 or `bin1` (`--encoding`). 📋 Runs on real boards are the owner's
> bench tests HT-8, HT-9 and, for `bin1`, HT-22 ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)).

You wrote firmware for a new board, or ported the RoboSimDevice library to one.
Before the app drives it, check that it speaks the device protocol
([DEVICE_PROTOCOL.md](DEVICE_PROTOCOL.md)) the way the app expects:

```bash
robotic-simulator conformance --serial /dev/ttyUSB0
```

That runs the **protocol** checks: the handshake, the capabilities, heartbeats,
the watchdog, telemetry, STOP priority and the refusals (`NACK`). **Nothing is
enabled or moved** at this level, so it's safe with the motors connected.
The tool prints one line per check and ends with `PASSED` or `FAILED`. The
exit code is 0 only if every check passed.

## What you need

- The backend installed (`pip install -e backend`, see [DEVELOPMENT.md](DEVELOPMENT.md)),
  which gives the `robotic-simulator` command.
- Your board flashed and connected by USB, or on the network.
- Close the app first: a serial port can have only one program on it, and a
  network board serves one client at a time.

## Step by step

**1. Find the port.** On Linux it's usually `/dev/ttyUSB0` or `/dev/ttyACM0`, on
macOS `/dev/cu.usbserial-…`, on Windows `COM3`. The app's connect wizard lists
them too.

**2. Run the protocol checks.**

```bash
robotic-simulator conformance --serial /dev/ttyACM0             # USB serial, 921600 baud
robotic-simulator conformance --serial COM3 --baud 115200       # another speed
robotic-simulator conformance --tcp 192.168.1.42                # Wi-Fi, port 5757
robotic-simulator conformance --tcp robot.local:6000            # another port
```

**3. Read the result.** Each line is `PASS`, `FAIL` or `skip`, the check's id and
its time. A failure says why and which line of the check failed:

```text
  FAIL  watchdog.silence                 0.41 s
        tripped after 312 ms — at assert wd <= elapsed <= wd * 1.1, … (checks.py:331)
```

`robotic-simulator conformance --list` lists every check with what it tests, in
plain words. Run one check again with `--check watchdog.silence`.

**Binary protocol v1.** By default every check runs in v0's JSON lines
(`--encoding json0`). If your firmware speaks `bin1`
([DEVICE_PROTOCOL.md §8](DEVICE_PROTOCOL.md#8-binary-protocol-v1-bin1-and-the-bandwidth)),
run the checks again in it:

```bash
robotic-simulator conformance --serial /dev/ttyACM0 --encoding bin1
```

Each link still starts in v0, then switches with `SET_ENCODING bin1`. The
device must accept it on every link: a device that doesn't offer `bin1`, or
refuses it, stops the run with a plain error before the first check. The
report's `target` gains `"encoding": "bin1"`.

**4. Keep a report.** `--json report.json` writes everything (the device's
identity and capabilities, each check's result and time) in the format of
[`schema/conformance-report-0.1.json`](schema/conformance-report-0.1.json).
Attach it to an issue or a pull request for a new board.

**5. Only then, the motion checks.** Level `motion` enables the motors and
moves them: moves, STOP modes, limits, the watchdog with a moving motor. Do the
bench checklist of [SAFETY.md §3](SAFETY.md) first:

1. The motor is **off the mechanism** (or has a flag on the shaft), and the
   driver's current limit is low.
2. You can reach the **E-stop**, and it cuts the motor power.
3. Nothing and nobody is near the moving parts.

```bash
robotic-simulator conformance --serial /dev/ttyACM0 --level motion --allow-motion
```

Without `--allow-motion`, `--level motion` stops with an error before it opens
the port. The tool prints the checklist again before the first check. The
checks configure each channel with fast test limits (±3 rad, 8 rad/s), with
the first motor and encoder type the channel lists, so expect up to three turns
either way. Press Ctrl-C to stop at any time; the device's watchdog stops the
motors when the tool goes quiet.

## Levels and checks

| Level | What it does | Motors |
|---|---|---|
| `protocol` (default) | `HELLO` within 50 ms; complete `HELLO_ACK` and `CAPABILITIES` (in several lines for many channels); an unknown version refused; heartbeats keep the watchdog quiet; silence trips it within `watchdog_ms` + 10 %, once; telemetry rate and fields; `HELLO` stops telemetry; STOP answered before 50 queued messages; bad lines (`INVALID`, `UNKNOWN_TYPE`, CRC errors) | never enabled, configured or moved |
| `motion` | everything above, plus: moves reach the target at the configured speed; `vel_max`; STOP modes `decel`, `hold`, `disable`; STOP discards queued motion; `ack: false`; `SET_ZERO`; `LIMIT`, `CONFIG`, `NOT_ENABLED` refusals, compared exactly as sent; driving past a limit; the watchdog stopping a moving motor and latching | enabled and moved |

**Phase 7 checks** (`p7.*`, DEVICE_PROTOCOL.md §9): run only on a device that
lists the feature or has the channel; anything else shows `skip`.

| Check | Level | What it checks |
|---|---|---|
| `p7.capabilities` | `protocol` | `dual_encoder` listed exactly when a channel has `encoder2`; such a channel reports `pos2`; an encoder-only channel has motor `["none"]` and no control modes |
| `p7.get_gains` | `protocol` | `GET_GAINS` answers `GAINS` with the channel's gain names (`INVALID` without gains, `CONFIG` for no such channel); a `SET_GAINS` shows in the next `GAINS` (then put back) |
| `p7.no_motor` | `motion` | an encoder-only channel: `ENABLE`, `SET_POSITION`, `SET_VELOCITY`, `TEST_MOVE` are `NO_MOTOR`; `ENABLE` for all leaves it disabled; it still measures |
| `p7.test_move` | `motion` | `TEST_MOVE` bounds on the device: `CONFIG` without `test_move_max` or while enabled, `LIMIT` past it; a move ends by `travel` (within 0.05 rad), by `timeout`, and by `STOP` (`stopped`), with one `TEST_MOVE_DONE` each, and leaves the channel disabled |
| `p7.servo` | `motion` | an RC servo: a `park` outside ±`range`/2 is `CONFIG`; `ENABLE` goes to `park`; a move arrives; `TEST_MOVE` is `NOT_SUPPORTED` |
| `p7.dual_encoder` | `motion` | bad `encoder2` and `pid_source: joint` without one are `CONFIG`; `SET_ZERO` zeroes `pos` and `pos2`; with `pid_source` `motor` and `joint` a move arrives and `pos2` agrees with `pos` (`ratio` 1) |

`TEST_MOVE` moves a motor: level `protocol` never sends it, like `ENABLE`.
A board with encoder-only or servo channels may fail older motion checks
that move channel 0 or 1 when one of those is such a channel: put the
motor channels first.

**The guarantee at level `protocol`:** every link the tool opens goes through a
guard that refuses to send `ENABLE`, `SET_POSITION`, `SET_VELOCITY`,
`SET_ZERO`, `CONFIGURE_JOINT` or `TEST_MOVE`. A check that tried would fail, and nothing
would reach the board (`backend/tests/test_conformance_tool.py` checks this).

**Skipped on a board:** some checks need a device *program* rather than a
board. They inject faults through its stdin test hooks (`FOLLOWING_ERROR`,
driver faults, a stalled motor, the E-stop), or start it with other options
(4 and 7 channels, a 50 ms watchdog, the watchdog before the first message).
On a board they show `skip`, and the bench tests HT-1…HT-6 cover them with
the real thing. A check that needs two channels is skipped on a one-channel
board. Skipped checks don't fail the run.

The checks read what your board says about itself: its channel count,
`watchdog_ms`, `max_telemetry_hz`, `features` and motor and encoder types. On a
board, which keeps its settings between checks, each motion check first
disables every channel and waits until it is **at rest**: below 0.04 rad/s and
its reading within 0.008 rad, both for 0.1 s (a drive that coasts when disabled,
like an ODrive in IDLE, may still be moving from the last check; a board that
reports a velocity of 0 while it drifts isn't at rest), then gives every channel the test limits and sets
its reading to 0 with `SET_ZERO` (that moves the reading, not the motor). A
joint still moving 2 s after STOP fails the check; the failure shows in the
motion check that runs next, not the one that left the joint moving. The
`SET_ZERO` check allows the reading to differ by twice its noise at rest (0 on a
device program), never more than 0.01 rad. A
board without `set_zero` should be powered up fresh before a motion run.

## Device programs: FakeDevice and `native_device`

The tool can also start a device program itself, a fresh copy for every check,
and then nothing is skipped:

```bash
robotic-simulator conformance --fake --level motion --allow-motion       # FakeDevice
pio run -e native_device -d firmware                                      # build the firmware for the PC
robotic-simulator conformance --spawn firmware/.pio/build/native_device/program --link tcp
```

`--link pty` (the default) serves it on a pseudo-terminal, `--link tcp` on
TCP like a Wi-Fi board. Any program with FakeDevice's command line works: it
takes `--pty` or `--tcp HOST:PORT`, `--channels N` and `--watchdog-ms MS`,
prints the port or address as its first line, and answers the test hooks on
stdin (`fault <CODE> <ch>`, `estop on|off`, `stall <ch> [on|off]`; see
[DEVELOPMENT.md](DEVELOPMENT.md)). For the Phase 7 checks, start it with the
Phase 7 options (FakeDevice and `native_device` both take them):

```bash
# every check, Phase 7 ones included, on two channels with joint encoders
robotic-simulator conformance --level motion --allow-motion \
  --spawn "firmware/.pio/build/native_device/program --phase7"
# the servo and the encoder-only checks, on channel 1 of a 2-channel device
robotic-simulator conformance --level motion --allow-motion --check p7.servo \
  --spawn "firmware/.pio/build/native_device/program --servo 1"
robotic-simulator conformance --level motion --allow-motion --check p7.no_motor \
  --spawn "firmware/.pio/build/native_device/program --phase7 --encoder-only 1"
``` That's the quickest way to test a port of
the library before you have a board: build it for the PC first.

## For developers

- The checks: `backend/src/robotic_simulator/conformance/checks.py`. Each one
  has an id, a level, a title and what it needs; a check fails by raising
  `AssertionError`.
- The pytest wrappers run every check, at both levels, against FakeDevice
  (`test_fake_device_conformance.py`) and `native_device`
  (`test_firmware_native.py`), over a pseudo-terminal and TCP; the `p7.*`
  checks against both with the Phase 7 options (`test_conformance_p7.py`,
  `test_firmware_p7.py`), in v0 and bin1;
  `device_conformance.py` holds the shared class. CI runs them in
  `.github/workflows/firmware.yml`, with the browser's hardware specs against
  `native_device` (`ROBOSIM_DEVICE_CMD`).
- The report schema is generated from the models in `conformance/report.py`:
  `python -m robotic_simulator.conformance.schema > docs/schema/conformance-report-0.1.json`.
- Adding a board is [HARDWARE_ABSTRACTION.md §7](HARDWARE_ABSTRACTION.md):
  this tool is its last step.
