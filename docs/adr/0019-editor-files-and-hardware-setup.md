# ADR-0019: Where the editor saves, and how hardware setup works

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
The robot editor saves robot files, and the per-joint hardware setup (the
owner's v6 "Hardware control": board, link, transceiver, pins, motor driver,
CAN ID, encoder, gear ratio) saves a hardware profile. Today robot files are
read from the repository's `robots/` and profiles from `profiles/`. v6 kept
its board and pin rules in JavaScript (`hw-catalog.js`) and sent a
configuration to the board at run time. In this platform the frontend must
not know boards (CLAUDE.md), and pins are compile-time firmware settings.

## Options considered
1. **Save into the repository folders** (`robots/`, `profiles/`).
   - Pro: nothing new.
   - Con: user files mix with the shipped ones and with git; an installed
     package has no writable `robots/`.
2. **A user data folder**, `~/.robotic_simulator/{robots,profiles}`
   (`ROBOTIC_SIMULATOR_HOME` or `--data-dir` to move it), listed next to the
   built-in files; a user file can't replace a built-in name. Names are
   `[a-z0-9_-]{1,64}`; writes are atomic; nothing outside the folder is
   touched. **Hardware setup** options come from the connected device's
   `CAPABILITIES` when there is one, and otherwise from a **catalog** of
   boards, links, CAN back ends, drivers and encoders kept as data in the
   backend (`hardware/catalog/*.yaml`, ported from v6's catalog: GPIO lists,
   reserved and strapping pins, defaults). The backend checks pins against
   the catalog and returns plain-words problems. The result is a hardware
   profile (mapping, gear ratio, CAN node id and encoder in the channel's
   `motor`/`encoder` settings, a `board` block with link, CAN back end and
   pins) and, for boards the catalog marks, a generated sketch using the
   simple Arduino API ([ADR-0015](0015-simple-arduino-api.md)).
   - Pro: shipped files stay clean; works installed; boards stay data, not
     UI code; one profile format.
   - Con: a new folder to document; the catalog must be kept in step with
     the firmware ports.
3. **Send the configuration to the board at run time** (v6's way).
   - Pro: no re-flash after a pin change.
   - Con: a protocol change (pins over the wire), and pin changes on a
     running board are a safety question; not needed for Phase 6.

## Decision
Option 2. The profile's `board` block is optional and informational for the
backend (it never changes what is sent to a device); it feeds the sketch
generator and the pin checks.

## Consequences
- `GET /api/robots` lists built-in and user robots (`source: "builtin" |
  "user"`); only user robots can be overwritten or deleted.
- The frontend never names a board: it renders the catalog it receives.
- Follow-up: P6-T6 (user folder, editor API), P6-T9 (catalog, profile
  `board` block, pin checks, sketch generator), P6-T10 (the setup UI).

## Revisit if
Boards need run-time pin configuration (then a protocol ADR and a SAFETY
review by the owner).
